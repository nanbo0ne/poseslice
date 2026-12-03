#include "AnatomyData.h"

#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/MemoryReader.h"

namespace
{
TSharedPtr<FJsonObject> ReadObject(const FString& Path)
{
    FString Text;
    TSharedPtr<FJsonObject> Object;
    if (FFileHelper::LoadFileToString(Text, *Path))
    {
        FJsonSerializer::Deserialize(TJsonReaderFactory<TCHAR>::Create(Text), Object);
    }
    return Object;
}

bool LoadParts(const FJsonObject& Object, TArray<FAnatomyPart>& Parts)
{
    const TArray<TSharedPtr<FJsonValue>>* Entries = nullptr;
    if (!Object.TryGetArrayField(TEXT("parts"), Entries)) return false;
    for (const auto& Entry : *Entries)
    {
        const TSharedPtr<FJsonObject> Item = Entry->AsObject();
        if (!Item) return false;
        FAnatomyPart Part;
        if (!Item->TryGetStringField(TEXT("id"), Part.Id) || !Item->TryGetStringField(TEXT("file"), Part.File)) return false;
        Item->TryGetStringField(TEXT("label"), Part.Label);
        Item->TryGetStringField(TEXT("layer"), Part.Layer);
        Item->TryGetStringField(TEXT("kind"), Part.Kind);
        Item->TryGetStringField(TEXT("volume_file"), Part.VolumeFile);
        const TArray<TSharedPtr<FJsonValue>>* Slots = nullptr;
        if (!Item->TryGetArrayField(TEXT("materials"), Slots)) return false;
        for (const auto& Slot : *Slots) Part.Materials.Add(Slot->AsString());
        Parts.Add(MoveTemp(Part));
    }
    return true;
}

void LoadMaterials(const FJsonObject& Object, TMap<FString, FAnatomyMaterial>& Materials)
{
    const TSharedPtr<FJsonObject>* Entries = nullptr;
    if (!Object.TryGetObjectField(TEXT("materials"), Entries)) return;
    for (const auto& Pair : (*Entries)->Values)
    {
        const auto Item = Pair.Value->AsObject();
        if (!Item) continue;
        FAnatomyMaterial Material;
        const TArray<TSharedPtr<FJsonValue>>* Color = nullptr;
        if (Item->TryGetArrayField(TEXT("base_color"), Color) && Color->Num() >= 3)
        {
            Material.Color = FLinearColor((*Color)[0]->AsNumber(), (*Color)[1]->AsNumber(), (*Color)[2]->AsNumber(),
                Color->Num() == 4 ? (*Color)[3]->AsNumber() : 1.);
        }
        double Value;
        if (Item->TryGetNumberField(TEXT("roughness"), Value)) Material.Roughness = Value;
        if (Item->TryGetNumberField(TEXT("metallic"), Value)) Material.Metallic = Value;
        if (Item->TryGetNumberField(TEXT("sss"), Value)) Material.Sss = Value;
        Item->TryGetStringField(TEXT("color_asset"), Material.ColorAsset);
        Item->TryGetStringField(TEXT("normal_asset"), Material.NormalAsset);
        Item->TryGetStringField(TEXT("roughness_asset"), Material.RoughnessAsset);
        Item->TryGetStringField(TEXT("opacity_asset"), Material.OpacityAsset);
        Item->TryGetStringField(TEXT("specular_asset"), Material.SpecularAsset);
        Materials.Add(FString(*Pair.Key), MoveTemp(Material));
    }
}
}

bool FAnatomyData::Load(FString& Error)
{
    Root = FPaths::Combine(FPaths::ProjectContentDir(), TEXT("AnatomyData"));
    const auto Human = ReadObject(FPaths::Combine(Root, TEXT("anatomy.json")));
    const auto Rooms = ReadObject(FPaths::Combine(Root, TEXT("environments.json")));
    if (!Human || !Rooms || !LoadParts(*Human, Parts) || Parts.IsEmpty())
    {
        Error = TEXT("缺少已构建的解剖资源。请先运行构建脚本。");
        return false;
    }
    LoadMaterials(*Human, Materials);
    LoadMaterials(*Rooms, Materials);
    const TArray<TSharedPtr<FJsonValue>>* LayerEntries = nullptr;
    if (Human->TryGetArrayField(TEXT("layers"), LayerEntries))
    {
        for (const auto& Entry : *LayerEntries)
        {
            const auto Object = Entry->AsObject();
            if (!Object) continue;
            FAnatomyLayer Layer;
            if (!Object->TryGetStringField(TEXT("id"), Layer.Id)) continue;
            Object->TryGetStringField(TEXT("label"), Layer.Label);
            Object->TryGetStringField(TEXT("exclusive"), Layer.Exclusive);
            Object->TryGetBoolField(TEXT("visible"), Layer.bVisible);
            Layers.Add(MoveTemp(Layer));
        }
    }

    const TArray<TSharedPtr<FJsonValue>>* Entries = nullptr;
    if (!Rooms->TryGetArrayField(TEXT("scenes"), Entries))
    {
        Error = TEXT("环境清单缺少场景列表。");
        return false;
    }
    for (const auto& Entry : *Entries)
    {
        const auto Item = Entry->AsObject();
        FAnatomyScene Scene;
        if (!Item || !Item->TryGetStringField(TEXT("id"), Scene.Id) || !LoadParts(*Item, Scene.Parts))
        {
            Error = TEXT("环境资源清单格式无效。");
            return false;
        }
        Item->TryGetStringField(TEXT("label"), Scene.Label);
        Item->TryGetStringField(TEXT("static_asset"), Scene.StaticAsset);
        Item->TryGetBoolField(TEXT("supine"), Scene.bSupine);
        for (const auto& Field : {TPair<const TCHAR*, FVector*>(TEXT("body_origin"), &Scene.BodyOrigin),
            {TEXT("camera_position"), &Scene.CameraPosition}, {TEXT("camera_target"), &Scene.CameraTarget}})
        {
            const TArray<TSharedPtr<FJsonValue>>* Values = nullptr;
            if (Item->TryGetArrayField(Field.Key, Values) && Values->Num() == 3)
            {
                *Field.Value = ToUnrealPoint({(*Values)[0]->AsNumber(), (*Values)[1]->AsNumber(), (*Values)[2]->AsNumber()});
            }
        }
        double Fov = Scene.CameraFov;
        Item->TryGetNumberField(TEXT("camera_fov"), Fov);
        Scene.CameraFov = Fov;
        Scenes.Add(MoveTemp(Scene));
    }
    if (Scenes.Num() != 4)
    {
        Error = TEXT("没有找到完整的四场景资源。");
        return false;
    }
    const int32 ApartmentIndex = Scenes.IndexOfByPredicate([](const FAnatomyScene& Scene) { return Scene.Id == TEXT("apartment"); });
    if (ApartmentIndex != INDEX_NONE)
    {
        Scenes[ApartmentIndex].Label = TEXT("现代客厅A · 日光");
        FAnatomyScene Sunset = Scenes[ApartmentIndex];
        Sunset.Id = TEXT("apartment_sunset");
        Sunset.Label = TEXT("现代客厅B · 夕阳");
        Scenes.Insert(MoveTemp(Sunset), ApartmentIndex + 1);
    }
    const int32 GalleryIndex = Scenes.IndexOfByPredicate([](const FAnatomyScene& Scene) { return Scene.Id == TEXT("gallery"); });
    if (GalleryIndex != INDEX_NONE)
    {
        Scenes[GalleryIndex].Label = TEXT("单光线A");
        FAnatomyScene Overhead = Scenes[GalleryIndex];
        Overhead.Id = TEXT("gallery_overhead");
        Overhead.Label = TEXT("单光线B");
        Overhead.CameraPosition = FVector(118., 302., 191.);
        Scenes.Insert(MoveTemp(Overhead), GalleryIndex + 1);
    }
    FAnatomyScene Inspection;
    Inspection.Id = TEXT("unlit");
    Inspection.Label = TEXT("无光照检查");
    Inspection.CameraPosition = FVector(96., 310., 163.);
    Inspection.CameraTarget = FVector(0., 0., 91.);
    Inspection.CameraFov = 62.f;
    Scenes.Add(MoveTemp(Inspection));
    return true;
}

bool FAnatomyData::ReadMesh(const FString& File, anatomy_cut::Mesh& Mesh, FString& Error) const
{
    TArray<uint8> Bytes;
    if (!FPaths::IsRelative(File) || File.Contains(TEXT("..")) ||
        !FFileHelper::LoadFileToArray(Bytes, *FPaths::Combine(Root, File)) || Bytes.Num() < 12 ||
        FMemory::Memcmp(Bytes.GetData(), "ANM1", 4) != 0)
    {
        Error = FString::Printf(TEXT("网格文件无法读取：%s"), *File);
        return false;
    }
    FMemoryReader Reader(Bytes);
    Reader.Seek(4);
    uint32 VertexCount = 0, TriangleCount = 0;
    Reader << VertexCount << TriangleCount;
    const uint64 RequiredBytes = 12ull + 32ull * VertexCount + 16ull * TriangleCount;
    if (RequiredBytes != static_cast<uint64>(Bytes.Num()))
    {
        Error = FString::Printf(TEXT("网格长度无效：%s"), *File);
        return false;
    }
    Mesh.vertices.resize(VertexCount);
    Mesh.triangles.resize(TriangleCount);
    for (auto& Vertex : Mesh.vertices)
    {
        float Value[8];
        for (float& Element : Value) Reader << Element;
        Vertex = {{Value[0], Value[1], Value[2]}, {Value[3], Value[4], Value[5]}, {Value[6], Value[7]}};
    }
    for (auto& Triangle : Mesh.triangles)
    {
        uint32 Slot;
        Reader << Triangle.indices[0] << Triangle.indices[1] << Triangle.indices[2] << Slot;
        if (Triangle.indices[0] >= VertexCount || Triangle.indices[1] >= VertexCount || Triangle.indices[2] >= VertexCount)
        {
            Error = FString::Printf(TEXT("网格索引超出范围：%s"), *File);
            return false;
        }
        Triangle.material = static_cast<int32>(Slot);
    }
    return !Reader.IsError();
}
