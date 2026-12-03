#include "AnatomyCutCore.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace fs = std::filesystem;
using namespace anatomy_cut;

namespace {
struct Entry {
    std::string name, layer, source, volume, kind;
};

bool ReadMesh(const fs::path& path, Mesh& mesh) {
    std::ifstream file(path, std::ios::binary);
    std::uint32_t header[3]{};
    file.read(reinterpret_cast<char*>(header), sizeof header);
    if (!file || header[0] != 0x314d4e41 ||
        fs::file_size(path) != 12ull + 32ull * header[1] + 16ull * header[2]) return false;
    mesh.vertices.resize(header[1]);
    mesh.triangles.resize(header[2]);
    for (auto& vertex : mesh.vertices) {
        float values[8]{};
        file.read(reinterpret_cast<char*>(values), sizeof values);
        vertex = {{values[0], values[1], values[2]}, {values[3], values[4], values[5]}, {values[6], values[7]}};
    }
    for (auto& triangle : mesh.triangles) {
        file.read(reinterpret_cast<char*>(triangle.indices.data()), sizeof(std::uint32_t) * 3);
        file.read(reinterpret_cast<char*>(&triangle.material), sizeof triangle.material);
    }
    return static_cast<bool>(file);
}

void WriteWord(std::ostream& output, std::uint32_t value) {
    output.write(reinterpret_cast<const char*>(&value), sizeof value);
}

void WriteName(std::ostream& output, const std::string& value) {
    WriteWord(output, static_cast<std::uint32_t>(value.size()));
    output.write(value.data(), static_cast<std::streamsize>(value.size()));
}

void WriteMesh(std::ostream& output, const Mesh& mesh) {
    WriteWord(output, static_cast<std::uint32_t>(mesh.vertices.size()));
    WriteWord(output, static_cast<std::uint32_t>(mesh.triangles.size()));
    for (const auto& vertex : mesh.vertices) {
        const auto& p = vertex.position;
        const auto& n = vertex.normal;
        const auto& uv = vertex.uv;
        const float attributes[] = {float(p.x), float(p.y), float(p.z), float(n.x), float(n.y), float(n.z), float(uv.x), float(uv.y)};
        output.write(reinterpret_cast<const char*>(attributes), sizeof attributes);
    }
    for (const auto& triangle : mesh.triangles) {
        output.write(reinterpret_cast<const char*>(triangle.indices.data()), sizeof(std::uint32_t) * 3);
        WriteWord(output, static_cast<std::uint32_t>(triangle.material));
    }
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "usage: anatomy_chest_qa data_root parts_list.tsv chest.ncq\n";
        return 1;
    }
    const fs::path root = argv[1];
    std::ifstream list(argv[2]);
    std::vector<Entry> entries;
    for (std::string line; std::getline(list, line);) {
        std::istringstream fields(line);
        Entry entry;
        if (std::getline(fields, entry.name, '\t') && std::getline(fields, entry.layer, '\t') &&
            std::getline(fields, entry.source, '\t') && std::getline(fields, entry.volume, '\t') &&
            std::getline(fields, entry.kind, '\t')) entries.push_back(std::move(entry));
    }
    if (entries.empty()) return 2;
    std::ofstream output(argv[3], std::ios::binary);
    if (!output) return 3;
    output.write("NCQ1", 4);
    WriteWord(output, static_cast<std::uint32_t>(entries.size()));

    constexpr Plane chest{{.08, .12, 1.}, 1.415};
    std::size_t surfaces = 0, caps = 0, unresolved = 0;
    for (const auto& entry : entries) {
        Mesh mesh, volume;
        if (!ReadMesh(root / entry.source, mesh) || (!entry.volume.empty() && !ReadMesh(root / entry.volume, volume))) {
            std::cerr << "Cannot read source: " << entry.source << '\n';
            return 4;
        }
        SectionOptions options;
        options.include_surface = true;
        options.align_fiber = entry.layer == "muscle";
        auto section = ComputeSection(PrepareMesh(std::move(mesh)), chest, options);
        if (!volume.vertices.empty()) {
            options.include_surface = false;
            auto shell = ComputeSection(PrepareMesh(std::move(volume)), chest, options);
            section.cap = std::move(shell.cap);
            section.closed_loops = shell.closed_loops;
            section.open_components = shell.open_components;
            section.invalid_domains = shell.invalid_domains;
        }
        if (entry.kind == "sheet") {
            section.cap = {};
            section.closed_loops = section.open_components = section.invalid_domains = 0;
        }
        WriteName(output, entry.name);
        WriteName(output, entry.layer);
        WriteMesh(output, section.surface);
        WriteMesh(output, section.cap);
        surfaces += section.surface.triangles.size();
        caps += section.cap.triangles.size();
        unresolved += section.open_components + section.invalid_domains;
        if (entry.layer == "heart" || entry.layer == "skin") {
            std::cout << entry.name << ": " << section.closed_loops << " closed contours, "
                      << section.open_components << " open, " << section.cap.triangles.size() << " cap triangles\n";
        }
    }
    std::cout << entries.size() << " source parts, " << surfaces << " cropped exterior triangles, " << caps
              << " cap triangles, " << unresolved << " unresolved domains\n";
    return output ? 0 : 5;
}
