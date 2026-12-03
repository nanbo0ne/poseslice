"""Cookable materials, textures, static rooms and the startup map for Unreal 5.8."""

import hashlib
import json
import math
import random
import shutil
import struct
from pathlib import Path
import zlib

import unreal as ue


PROJECT = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir()))
DATA = PROJECT / 'AnatomyData'
STAGED = PROJECT / 'Content' / 'AnatomyData'
ASSETS = '/Game/Anatomy'
EDIT = ue.MaterialEditingLibrary
LIBRARY = ue.EditorAssetLibrary
TOOLS = ue.AssetToolsHelpers.get_asset_tools()


def texture(path, mode):
    with path.open('rb') as source:
        content = hashlib.file_digest(source, 'sha256').digest()
    name = 'T_' + hashlib.sha256(mode.encode('ascii') + content).hexdigest()[:20]
    target = f'{ASSETS}/Textures/{name}'
    asset = LIBRARY.load_asset(target) if LIBRARY.does_asset_exist(target) else None
    if asset is None:
        # Interchange can ignore destination_name and name assets from the input file.
        source = PROJECT / 'Intermediate' / 'AnatomyTextureImports' / (name + path.suffix.lower())
        source.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, source)
        task = ue.AssetImportTask()
        task.set_editor_property('filename', str(source))
        task.set_editor_property('destination_path', f'{ASSETS}/Textures')
        task.set_editor_property('destination_name', name)
        task.set_editor_property('automated', True)
        task.set_editor_property('save', False)
        TOOLS.import_asset_tasks([task])
        imported = [value for value in task.get_objects() if isinstance(value, ue.Texture2D)]
        if len(imported) != 1:
            raise RuntimeError(f'Texture import failed: {path}')
        asset = imported[0]
    compression = ue.TextureCompressionSettings.TC_NORMALMAP if mode == 'normal' else ue.TextureCompressionSettings.TC_DEFAULT
    asset.set_editor_property('compression_settings', compression)
    asset.set_editor_property('srgb', mode == 'color')
    if mode == 'normal':
        asset.set_editor_property('flip_green_channel', False)
    LIBRARY.save_loaded_asset(asset)
    return asset


def generated_texture(name, width, height, rows, mode):
    def chunk(kind, payload):
        return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', zlib.crc32(kind + payload))

    path = PROJECT / 'Intermediate' / 'AnatomyMaterials' / f'{name}.png'
    path.parent.mkdir(parents=True, exist_ok=True)
    packed_rows = b''.join(b'\x00' + row for row in rows)
    header = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header)
                     + chunk(b'IDAT', zlib.compress(packed_rows)) + chunk(b'IEND', b''))
    return texture(path, mode)


def swatch(name, rgb, mode):
    return generated_texture(name, 8, 8, (bytes(rgb) * 8,) * 8, mode)


def skin_pore_texture():
    size = 128
    heights = [[0.] * size for _ in range(size)]
    generator = random.Random(5801)
    # Repeatable, tileable depressions. This detail map is procedural rather than a skin scan.
    for y in range(0, size, 8):
        for x in range(0, size, 8):
            center_y = y + generator.randint(1, 6)
            center_x = x + generator.randint(1, 6)
            depth = generator.uniform(.22, .58)
            radius = generator.uniform(.7, 1.4)
            for dy in range(-4, 5):
                for dx in range(-4, 5):
                    heights[(center_y + dy) % size][(center_x + dx) % size] -= (
                        depth * math.exp(-(dx * dx + dy * dy) / (2 * radius * radius)))
    rows = []
    for y in range(size):
        row = bytearray()
        for x in range(size):
            normal_x = .5 * (heights[y][(x - 1) % size] - heights[y][(x + 1) % size])
            normal_y = .5 * (heights[(y - 1) % size][x] - heights[(y + 1) % size][x])
            length = math.sqrt(normal_x * normal_x + normal_y * normal_y + 1)
            row.extend(round((.5 + .5 * axis / length) * 255) for axis in (normal_x, normal_y, 1.))
        rows.append(row)
    return generated_texture('SkinPores-v1', size, size, rows, 'normal')


class MaterialGraph:
    def __init__(self, name, masked=False, subsurface=False):
        path = f'{ASSETS}/Materials/{name}'
        self.material = LIBRARY.load_asset(path) if LIBRARY.does_asset_exist(path) else TOOLS.create_asset(
            name, f'{ASSETS}/Materials', ue.Material, ue.MaterialFactoryNew())
        EDIT.delete_all_material_expressions(self.material)
        mode = ue.BlendMode.BLEND_MASKED if masked else ue.BlendMode.BLEND_OPAQUE
        self.material.set_editor_property('blend_mode', mode)
        self.material.set_editor_property('two_sided', masked)
        self.material.set_editor_property('shading_model', ue.MaterialShadingModel.MSM_SUBSURFACE
                                          if subsurface else ue.MaterialShadingModel.MSM_DEFAULT_LIT)
        self.material.set_editor_property('use_material_attributes', False)
        self.index = 0

    def node(self, kind, **fields):
        index = self.index
        self.index += 1
        obj = EDIT.create_material_expression(self.material, getattr(ue, 'MaterialExpression' + kind),
                                              -1800 + 260 * (index // 7), 160 * (index % 7))
        for field, value in fields.items():
            obj.set_editor_property(field, value)
        return obj

    def scalar(self, name, value):
        return self.node('ScalarParameter', parameter_name=name, default_value=value)

    def vector(self, name, values):
        return self.node('VectorParameter', parameter_name=name, default_value=ue.LinearColor(*values))

    @staticmethod
    def connect(source, target, socket):
        expression, output = source if isinstance(source, tuple) else (source, '')
        if not EDIT.connect_material_expressions(expression, output, target, socket):
            raise RuntimeError(f'Cannot connect {expression.get_name()}.{output} to {target.get_name()}.{socket}')

    def wire(self, kind, connections, **fields):
        obj = self.node(kind, **fields)
        for socket, source in connections.items():
            self.connect(source, obj, socket)
        return obj

    def output(self, node, prop):
        expression, output = node if isinstance(node, tuple) else (node, '')
        if not EDIT.connect_material_property(expression, output, getattr(ue.MaterialProperty, 'MP_' + prop)):
            raise RuntimeError(f'Cannot connect material output {prop}')

    def finish(self):
        EDIT.recompile_material(self.material)
        LIBRARY.save_loaded_asset(self.material)


def build_skin_profile():
    directory = f'{ASSETS}/Materials'
    name = 'SSP_AnatomicalSkin'
    path = f'{directory}/{name}'
    profile = LIBRARY.load_asset(path) if LIBRARY.does_asset_exist(path) else TOOLS.create_asset(
        name, directory, ue.SubsurfaceProfile, ue.SubsurfaceProfileFactory())
    settings = profile.get_editor_property('settings')
    fields = {
        'enable_burley': True,
        'enable_mean_free_path': True,
        'surface_albedo': ue.LinearColor(.56, .34, .25, 1.),
        'mean_free_path_color': ue.LinearColor(1., .65, .46, 1.),
        'mean_free_path_distance': .43,
        'world_unit_scale': 1.,
        'tint': ue.LinearColor(.62, .55, .50, 1.),
        'roughness0': .99,
        'roughness1': 1.09,
        'lobe_mix': .65,
        'extinction_scale': 5.,
        'transmission_tint_color': ue.LinearColor(.13, .10, .08, 1.),
    }
    for field, value in fields.items():
        settings.set_editor_property(field, value)
    profile.set_editor_property('settings', settings)
    LIBRARY.save_loaded_asset(profile)
    return profile


def skin_scattering(graph, profile, unlit):
    graph.material.set_editor_property('shading_model', ue.MaterialShadingModel.MSM_SUBSURFACE_PROFILE)
    graph.material.set_editor_property('subsurface_profile', profile)
    # A uniform profile avoids adjacent pixels choosing different GBuffer/shadow paths.
    strength = graph.wire('Multiply', {'A': graph.scalar('SkinDiffuseScatter', .86), 'B': graph.node('Constant', r=.67)})
    # Unlit inspection outputs emissive albedo and does not need the profile recombination.
    lit = graph.wire('OneMinus', {'': unlit})
    graph.output(graph.wire('Multiply', {'A': strength, 'B': lit}), 'OPACITY')


def skin_light_rim(graph, albedo):
    geometric = graph.wire('VertexInterpolator', {'VS': graph.node('VertexNormalWS')})
    parameters = {
        'SurfacePoint': graph.node('WorldPosition'),
        'CameraRay': graph.node('CameraVectorWS'),
        'SurfaceNormal': geometric,
        'SkinAlbedo': albedo,
        'EdgeTransmission': graph.scalar('SkinEdgeTransmission', 0.),
        'EdgeTransmissionWidth': graph.scalar('SkinEdgeTransmissionWidth', 1.),
    }
    for index in range(3):
        parameters[f'LampPosition{index}'] = (graph.vector(f'SkinRimLightPosition{index}', (0., 0., 0., 0.)), 'RGBA')
        parameters[f'LampColor{index}'] = graph.vector(f'SkinRimLightColor{index}', (0., 0., 0., 0.))
        parameters[f'LampCone{index}'] = (graph.vector(f'SkinRimLightCone{index}', (0., 0., 0., -1.)), 'RGBA')
    inputs = []
    for name in parameters:
        slot = ue.CustomInput()
        slot.set_editor_property('input_name', name)
        inputs.append(slot)
    return graph.wire('Custom', parameters, inputs=inputs, output_type=ue.CustomMaterialOutputType.CMOT_FLOAT3,
                      description='Calibratable skin edge from direct light and soft bounce', code='''
float Enabled = saturate(EdgeTransmission);
if (Enabled <= 0.0) return float3(0.0, 0.0, 0.0);
float3 N = normalize(SurfaceNormal.xyz);
float3 V = normalize(CameraRay.xyz);
float Facing = dot(N, V);
// On a round local cross-section, 1 - sqrt(1 - dot(N, V)^2) is the projected
// depth in from the contour as a fraction of radius. Scale that depth, then invert.
float2 BaseBand = float2(0.028, 0.47);
float2 ProfileRadius = sqrt(1.0 - BaseBand * BaseBand);
float RatioDelta = clamp(EdgeTransmissionWidth, 0.10, 1.90) - 1.0;
float2 DepthDelta = (1.0 - ProfileRadius) * RatioDelta;
float2 Band = RatioDelta == 0.0 ? BaseBand :
    sqrt(saturate(BaseBand * BaseBand + DepthDelta * (2.0 * ProfileRadius - DepthDelta)));
float Grazing = 1.0 - smoothstep(Band.x, Band.y, abs(Facing));
if (Grazing <= 0.0) return float3(0.0, 0.0, 0.0);
float Edge = Grazing * lerp(0.62, 1.0, Grazing);
// Orient smoothly at grazing incidence to avoid a flash as the interpolated normal crosses the rim.
N *= 2.0 * smoothstep(-0.075, 0.075, Facing) - 1.0;

float4 Positions[3] = {LampPosition0, LampPosition1, LampPosition2};
float3 Colors[3] = {LampColor0.xyz, LampColor1.xyz, LampColor2.xyz};
float4 Cones[3] = {LampCone0, LampCone1, LampCone2};
float3 LumaWeights = float3(0.2126, 0.7152, 0.0722);
float3 Lift = float3(0.0, 0.0, 0.0);
[unroll] for (int i = 0; i < 3; ++i)
{
    float3 Color = max(0.0, Colors[i]);
    if (max(Color.r, max(Color.g, Color.b)) <= 0.0) continue;
    float4 Position = Positions[i];
    bool IsLocal = Position.w > 0.0;
    float3 Delta = IsLocal ? Position.xyz - SurfacePoint.xyz : Position.xyz;
    float DistanceSquared = dot(Delta, Delta);
    if (DistanceSquared < 0.000001) continue;
    float3 L = Delta * rsqrt(DistanceSquared);

    float Range = 1.0;
    if (IsLocal)
    {
        float Cutoff = saturate(1.0 - DistanceSquared * Position.w * Position.w);
        Range = Cutoff * Cutoff / (1.0 + DistanceSquared / 42025.0);
    }
    float4 Cone = Cones[i];
    if (Cone.w > -0.99)
    {
        float3 SpotAxis = Cone.xyz * rsqrt(max(0.000001, dot(Cone.xyz, Cone.xyz)));
        float InnerCos = min(1.0, Cone.w + max(0.002, (1.0 - Cone.w) * 0.43));
        Range *= smoothstep(Cone.w, max(Cone.w + 0.000001, InnerCos), dot(-L, SpotAxis));
    }
    float ViewToLight = dot(V, L);
    float Side = 1.0 - smoothstep(-0.34, 0.55, ViewToLight);
    float ShadowEdge = 1.0 - smoothstep(0.14, 0.88, dot(N, L));
    float StrongSource = smoothstep(0.16, 1.10, dot(Color, LumaWeights) * Range);
    float BounceDirection = 1.0 - smoothstep(0.08, 0.93, ViewToLight);
    // Soft indirect lift reaches both silhouettes, including the side away from the lamp.
    float Bounce = StrongSource * lerp(0.17, 0.55, BounceDirection);
    Lift += Color * (Range * (Side * ShadowEdge + Bounce));
}

// Keep a hue response to the actual light, then bind the lift instead of clipping it.
float Luma = dot(Lift, LumaWeights);
float3 WarmLift = lerp(Lift, Luma * float3(1.0, 0.65, 0.52), 0.49) * float3(1.0, 0.91, 0.80);
float Peak = max(WarmLift.r, max(WarmLift.g, WarmLift.b));
float SkinTone = lerp(0.69, 1.0, saturate(dot(SkinAlbedo.xyz, LumaWeights)));
return WarmLift * (0.420 * Enabled * SkinTone * Edge / (1.0 + Peak));
''')


def build_surface(name, placeholders, masked=False, subsurface=False, pores=None, skin_profile=None):
    graph = MaterialGraph(name, masked, subsurface)
    color, linear, normal = placeholders
    white = graph.node('Constant', r=1.)
    base = graph.vector('Tint', (1., 1., 1., 1.))
    color_sample = graph.node('TextureSampleParameter2D', parameter_name='Albedo', texture=color,
                              sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_COLOR)
    albedo = graph.wire('Multiply', {'A': base, 'B': color_sample})
    graph.output(albedo, 'BASE_COLOR')
    rim = skin_light_rim(graph, albedo) if skin_profile is not None else None
    unlit = inspection_color(graph, albedo, rim)
    normal_sample = graph.node('TextureSampleParameter2D', parameter_name='NormalMap', texture=normal,
                               sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    if skin_profile is not None:
        normal_sample = graph.wire('LinearInterpolate', {'A': graph.node('Constant3Vector', constant=ue.LinearColor(0., 0., 1., 1.)),
              'B': normal_sample, 'Alpha': graph.scalar('SkinNormalStrength', .70)})
    if pores is not None:
        pore_sample = graph.wire('TextureSampleParameter2D', {
            '': graph.node('TextureCoordinate', u_tiling=18., v_tiling=18.),
        }, parameter_name='PoreNormal', texture=pores, sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_NORMAL)
        detail = graph.wire('Multiply', {'A': pore_sample, 'B': graph.scalar('PoreStrength', .040)})
        normal_sample = graph.wire('Normalize', {'': graph.wire('Add', {'A': normal_sample, 'B': detail})})
    graph.output(normal_sample, 'NORMAL')
    rough_sample = graph.node('TextureSampleParameter2D', parameter_name='RoughnessMap', texture=linear,
                              sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    rough = graph.wire('LinearInterpolate', {'A': graph.scalar('Roughness', .5), 'B': (rough_sample, 'R'),
                                            'Alpha': graph.scalar('UseRoughnessMap', 0.)})
    if skin_profile is not None:
        rough = graph.wire('LinearInterpolate', {'A': graph.node('Constant', r=.46), 'B': graph.node('Constant', r=.75), 'Alpha': rough})
    graph.output(rough, 'ROUGHNESS')
    specular_sample = graph.node('TextureSampleParameter2D', parameter_name='SpecularMap', texture=linear,
                                 sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    specular_range = graph.wire('LinearInterpolate', {'A': graph.node('Constant', r=.15 if skin_profile else .16),
                                                      'B': graph.node('Constant', r=.26 if skin_profile else .48),
                                                      'Alpha': (specular_sample, 'R')})
    specular = graph.wire('LinearInterpolate', {'A': graph.scalar('Specular', .21 if skin_profile else .32), 'B': specular_range,
                                               'Alpha': graph.scalar('UseSpecularMap', 0.)})
    if skin_profile is not None:
        specular = graph.wire('Multiply', {'A': specular, 'B': graph.scalar('SkinSpecularScale', 1.)})
    graph.output(specular, 'SPECULAR')
    graph.output(graph.scalar('Metallic', 0.), 'METALLIC')
    if skin_profile is not None:
        skin_scattering(graph, skin_profile, unlit)
    elif subsurface:
        scattering = graph.wire('Multiply', {'A': albedo, 'B': graph.scalar('Scattering', .18)})
        graph.output(scattering, 'SUBSURFACE_COLOR')
    if masked:
        position = graph.node('WorldPosition')
        normal_vec = graph.vector('ClipNormal', (0., 0., 1., 0.))
        dot = graph.wire('DotProduct', {'A': position, 'B': normal_vec})
        delta = graph.wire('Subtract', {'A': graph.scalar('ClipOffset', 0.), 'B': dot})
        sharp = graph.wire('Multiply', {'A': delta, 'B': graph.node('Constant', r=100.)})
        mask = graph.wire('Saturate', {'': graph.wire('Add', {'A': sharp, 'B': graph.node('Constant', r=.5)})})
        section = graph.wire('LinearInterpolate', {'A': white, 'B': mask, 'Alpha': graph.scalar('ClipEnabled', 0.)})
        alpha = graph.node('TextureSampleParameter2D', parameter_name='OpacityMap', texture=linear,
                           sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
        opacity = graph.wire('Multiply', {'A': (alpha, 'R'), 'B': graph.scalar('Opacity', 1.)})
        graph.output(graph.wire('Multiply', {'A': section, 'B': opacity}), 'OPACITY_MASK')
    graph.finish()


def build_cap():
    graph = MaterialGraph('M_SectionCap')
    scale = graph.wire('ComponentMask', {'': graph.vector('ReliefScale', (15., 15., 0., 0.))},
                       r=True, g=True, b=False, a=False)
    grain_uv = graph.wire('Multiply', {'A': graph.node('TextureCoordinate'), 'B': scale})
    grain = graph.wire('TextureSample', {'': grain_uv}, texture=soft_tissue_grain(),
                       sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    half = graph.node('Constant', r=.5)
    tone = graph.wire('Subtract', {'A': (grain, 'R'), 'B': half})
    variation = graph.wire('Multiply', {'A': tone, 'B': graph.scalar('GrainContrast', .072)})
    grade = graph.wire('Add', {'A': variation, 'B': graph.node('Constant', r=1.)})
    base = graph.vector('Tint', (.45, .15, .13, 1.))
    albedo = graph.wire('Multiply', {'A': base, 'B': grade})
    graph.output(albedo, 'BASE_COLOR')
    inspection_color(graph, albedo)
    # Keep the cap normal tied to the real cut geometry so grazing light does
    # not turn procedural detail into repeating highlights and shadow bands.
    facets = graph.wire('Subtract', {'A': (grain, 'G'), 'B': half})
    enabled = graph.wire('OneMinus', {'': graph.scalar('SmoothSection', 0.)})
    strength = graph.wire('Multiply', {'A': graph.scalar('ReliefStrength', .45),
                                     'B': graph.node('Constant', r=.20)})
    rough_grain = graph.wire('Multiply', {'A': facets, 'B': graph.wire('Multiply', {'A': enabled, 'B': strength})})
    roughness = graph.wire('Add', {'A': graph.scalar('Roughness', .64), 'B': rough_grain})
    graph.output(graph.wire('Saturate', {'': roughness}), 'ROUGHNESS')
    graph.finish()


def trabecular_grain():
    size, cells = 256, 11
    rng = random.Random(5217)
    sites = [(rng.uniform(.17, .83), rng.uniform(.17, .83)) for _ in range(cells * cells)]
    rows = []
    for y in range(size):
        row = bytearray()
        for x in range(size):
            u, v = x * cells / size, y * cells / size
            candidates = []
            for j in (int(v) - 1, int(v), int(v) + 1):
                for i in (int(u) - 1, int(u), int(u) + 1):
                    a, b = sites[(j % cells) * cells + (i % cells)]
                    dx, dy = i + a - u, j + b - v
                    candidates.append((dx * dx + dy * dy, dx, dy))
            candidates.sort()
            first, second = candidates[:2]
            separation = ((second[1] - first[1]) ** 2 + (second[2] - first[2]) ** 2) ** .5
            ridge_distance = (second[0] - first[0]) / max(.1, 2. * separation)
            # Model the pale trabecular ridges above the colored interstices.
            ridge = max(0., min(1., (.145 - ridge_distance) / .115))
            ridge = ridge * ridge * (3. - 2. * ridge)
            body = max(.68, min(1., .78 + .11 * first[0] + rng.uniform(-.056, .056)))
            row.extend((round(255 * ridge), round(255 * body), 128))
        rows.append(row)
    return generated_texture('TrabecularCutGrain', size, size, rows, 'linear')


def build_marrow_cap():
    graph = MaterialGraph('M_MarrowSection')
    scale = graph.wire('ComponentMask', {'': graph.vector('ReliefScale', (22., 22., 0., 0.))},
                       r=True, g=True, b=False, a=False)
    uv = graph.wire('Multiply', {'A': graph.node('TextureCoordinate'), 'B': scale})
    pattern = graph.wire('TextureSample', {'': uv}, texture=trabecular_grain(),
                         sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    interstices = graph.wire('Multiply', {'A': graph.vector('Tint', (.50, .22, .11, 1.)), 'B': (pattern, 'G')})
    struts = graph.vector('StrutColor', (.68, .44, .28, 1.))
    albedo = graph.wire('LinearInterpolate', {'A': interstices, 'B': struts, 'Alpha': (pattern, 'R')})
    graph.output(albedo, 'BASE_COLOR')
    inspection_color(graph, albedo)
    graph.output(graph.scalar('Roughness', .77), 'ROUGHNESS')
    graph.finish()


def soft_tissue_grain():
    size = 256
    rng = random.Random(1083)
    octaves = ((5, .44), (11, .30), (23, .17), (47, .09))
    tone_layers = [(count, weight, [rng.uniform(-1., 1.) for _ in range(count * count)])
                   for count, weight in octaves]
    rough_layers = [(count, weight, [rng.uniform(-1., 1.) for _ in range(count * count)])
                    for count, weight in octaves]

    def noise(layers, x, y):
        result = 0.
        for count, weight, samples in layers:
            u, v = x * count / size, y * count / size
            left, top = int(u), int(v)
            right, bottom = (left + 1) % count, (top + 1) % count
            fx, fy = u - left, v - top
            fx, fy = fx * fx * (3. - 2. * fx), fy * fy * (3. - 2. * fy)
            a = samples[top * count + left] * (1. - fx) + samples[top * count + right] * fx
            b = samples[bottom * count + left] * (1. - fx) + samples[bottom * count + right] * fx
            result += weight * (a * (1. - fy) + b * fy)
        return round(127.5 * (1. + result))

    rows = []
    for y in range(size):
        row = bytearray()
        for x in range(size):
            row.extend((noise(tone_layers, x, y), noise(rough_layers, x, y), 128))
        rows.append(row)
    return generated_texture('TissueCutGrain', size, size, rows, 'linear')


def section_normal(graph, detailed, strength):
    flat = graph.vector('FlatSectionNormal', (0., 0., 1., 1.))
    enabled = graph.wire('OneMinus', {'': graph.scalar('SmoothSection', 0.)})
    weight = graph.wire('Multiply', {'A': enabled, 'B': graph.scalar('ReliefStrength', strength)})
    graph.output(graph.wire('LinearInterpolate', {'A': flat, 'B': detailed, 'Alpha': weight}), 'NORMAL')


def inspection_color(graph, color, lit_emission=None):
    unlit = graph.scalar('InspectionUnlit', 0.)
    emission = graph.wire('Multiply', {'A': color, 'B': unlit})
    if lit_emission is not None:
        gate = graph.wire('OneMinus', {'': unlit})
        rim = graph.wire('Multiply', {'A': lit_emission, 'B': gate})
        emission = graph.wire('Add', {'A': emission, 'B': rim})
    graph.output(emission, 'EMISSIVE_COLOR')
    return unlit


def build_inspection_backdrop():
    graph = MaterialGraph('M_InspectionBackdrop')
    graph.material.set_editor_property('shading_model', ue.MaterialShadingModel.MSM_UNLIT)
    graph.material.set_editor_property('two_sided', True)
    graph.output(graph.vector('Background', (.085, .092, .106, 1.)), 'EMISSIVE_COLOR')
    graph.finish()


def build_cut_guide(name, opacity, disable_depth_test):
    graph = MaterialGraph(name)
    graph.material.set_editor_property('blend_mode', ue.BlendMode.BLEND_TRANSLUCENT)
    graph.material.set_editor_property('shading_model', ue.MaterialShadingModel.MSM_UNLIT)
    graph.material.set_editor_property('two_sided', True)
    graph.material.set_editor_property('disable_depth_test', disable_depth_test)
    graph.material.set_editor_property('use_translucency_vertex_fog', False)
    graph.output(graph.vector('GuideColor', (.12, .66, .88, 1.)), 'EMISSIVE_COLOR')
    graph.output(graph.scalar('GuideOpacity', opacity), 'OPACITY')
    graph.finish()


def build_apartment_sky():
    graph = MaterialGraph('M_ApartmentSky')
    graph.material.set_editor_property('shading_model', ue.MaterialShadingModel.MSM_UNLIT)
    graph.material.set_editor_property('two_sided', True)
    graph.material.set_editor_property('is_sky', True)
    parameters = {
        'CameraRay': graph.node('CameraVectorWS'),
        'Warmth': graph.scalar('Sunset', 0.),
        'SunOut': graph.vector('SunDirection', (-.139, -.990, .135, 0.)),
    }
    inputs = []
    for name in parameters:
        slot = ue.CustomInput()
        slot.set_editor_property('input_name', name)
        inputs.append(slot)
    sky = graph.wire('Custom', parameters, inputs=inputs, output_type=ue.CustomMaterialOutputType.CMOT_FLOAT3,
                     description='Sky color from the world-space viewing ray', code='''
float3 Ray = normalize(-CameraRay.xyz);
float3 Sun = SunOut.xyz;
Sun = normalize(dot(Sun, Sun) > 0.000001 ? Sun : float3(-0.139, -0.990, 0.135));
float Blend = saturate(Warmth);
float Height = pow(saturate(Ray.z), 0.60);
float AcrossHorizon = smoothstep(-0.28, 0.025, Ray.z);
float ToSun = saturate(dot(Ray, Sun));

float3 Noon = lerp(float3(0.59, 0.72, 0.83), float3(0.105, 0.32, 0.61), Height);
Noon = lerp(float3(0.26, 0.34, 0.40), Noon, AcrossHorizon);
float TowardSunset = pow(ToSun, 4.0);
float3 EveningHorizon = lerp(float3(0.57, 0.29, 0.34), float3(0.96, 0.38, 0.15), TowardSunset);
float3 Evening = lerp(EveningHorizon, float3(0.105, 0.16, 0.32), Height);
float3 GroundHaze = lerp(float3(0.26, 0.135, 0.205), float3(0.54, 0.23, 0.105), ToSun * ToSun);
Evening = lerp(GroundHaze, Evening, AcrossHorizon);

// Layer fine cirrus along the horizon, fading both near the ground and overhead.
float Along = 0.79 * Ray.x + 0.61 * Ray.y;
float Crosswind = -0.61 * Ray.x + 0.79 * Ray.y;
float Wisps = 0.50 * sin(54.0 * Ray.z + 1.7 * sin(9.0 * Along + 5.0 * Crosswind))
    + 0.32 * sin(102.0 * Ray.z + 5.0 * Along - 7.0 * Crosswind)
    + 0.18 * sin(22.0 * Along + 5.0 * Crosswind + 23.0 * Ray.z);
float Clouds = smoothstep(0.22, 0.83, Wisps) * smoothstep(-0.04, 0.075, Ray.z)
    * (1.0 - smoothstep(0.48, 0.86, Ray.z));
Noon = lerp(Noon, float3(0.84, 0.88, 0.91), 0.48 * Clouds);
float3 EveningCloud = lerp(float3(0.49, 0.40, 0.46), float3(0.95, 0.66, 0.43), TowardSunset);
Evening = lerp(Evening, EveningCloud, 0.50 * Clouds);

float Glow = pow(ToSun, 35.0) * smoothstep(-0.04, 0.02, Ray.z);
float Disk = smoothstep(0.99987, 0.99996, ToSun) * smoothstep(-0.012, 0.015, Ray.z);
float3 SunTint = lerp(float3(1.0, 0.91, 0.73), float3(1.0, 0.63, 0.35), Blend);
return lerp(Noon * 3.75, Evening * 3.10, Blend) + SunTint * (0.57 * Glow + 2.55 * Disk);
''')
    graph.output(sky, 'EMISSIVE_COLOR')
    graph.finish()


def build_lung_cap():
    size = 256
    depressions = [[0.] * size for _ in range(size)]
    generator = random.Random(23569)
    for step, depths, radii in ((5, (.16, .47), (.48, 1.05)), (19, (.22, .53), (1.4, 2.8))):
        for y in range(0, size, step):
            for x in range(0, size, step):
                center_x, center_y = x + generator.randrange(step), y + generator.randrange(step)
                depth, radius = generator.uniform(*depths), generator.uniform(*radii)
                reach = math.ceil(radius * 2.5)
                for dy in range(-reach, reach + 1):
                    for dx in range(-reach, reach + 1):
                        value = depth * math.exp(-(dx * dx + dy * dy) / (2. * radius * radius))
                        depressions[(center_y + dy) % size][(center_x + dx) % size] += value
    tone_rows, normal_rows = [], []
    for y in range(size):
        tones, normals = bytearray(), bytearray()
        for x in range(size):
            shade = round(255 * max(.25, 1. - depressions[y][x] * .82))
            tones.extend((shade, shade, shade))
            nx = depressions[y][(x + 1) % size] - depressions[y][(x - 1) % size]
            ny = depressions[(y + 1) % size][x] - depressions[(y - 1) % size][x]
            length = math.sqrt(nx * nx + ny * ny + 1.)
            normals.extend(round(127.5 * (axis / length + 1.)) for axis in (nx, ny, 1.))
        tone_rows.append(tones)
        normal_rows.append(normals)
    tone = generated_texture('LungCutTone', size, size, tone_rows, 'linear')
    normal = generated_texture('LungCutNormal', size, size, normal_rows, 'normal')
    graph = MaterialGraph('M_LungSection', subsurface=True)
    coordinates = graph.node('TextureCoordinate', u_tiling=18., v_tiling=18.)
    detail = graph.wire('TextureSample', {'': coordinates}, texture=tone,
                        sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    color = graph.wire('Multiply', {'A': graph.vector('Tint', (.52, .23, .21, 1.)), 'B': (detail, 'R')})
    graph.output(color, 'BASE_COLOR')
    inspection_color(graph, color)
    detailed = graph.wire('TextureSample', {'': coordinates}, texture=normal,
                          sampler_type=ue.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    section_normal(graph, detailed, .72)
    graph.output(graph.scalar('Roughness', .58), 'ROUGHNESS')
    graph.output(graph.wire('Multiply', {'A': color, 'B': graph.node('Constant', r=.22)}), 'SUBSURFACE_COLOR')
    graph.finish()


def import_scene_mesh(scene):
    raw = scene.get('fbx')
    if not raw:
        return
    # Import the open gallery as a fresh asset so an earlier roof material slot is not retained.
    name = {
        'apartment': 'SM_apartment_open_windows',
        'gallery': 'SM_gallery_open',
    }.get(scene['id'], 'SM_' + scene['id'])
    options = ue.FbxImportUI()
    options.set_editor_property('automated_import_should_detect_type', False)
    options.set_editor_property('mesh_type_to_import', ue.FBXImportType.FBXIT_STATIC_MESH)
    options.set_editor_property('import_materials', False)
    options.set_editor_property('import_textures', False)
    options.set_editor_property('import_animations', False)
    options.set_editor_property('import_as_skeletal', False)
    settings = options.get_editor_property('static_mesh_import_data')
    settings.set_editor_property('combine_meshes', True)
    settings.set_editor_property('generate_lightmap_u_vs', False)
    task = ue.AssetImportTask()
    task.set_editor_property('filename', str(DATA / raw))
    task.set_editor_property('destination_path', f'{ASSETS}/Environments')
    task.set_editor_property('destination_name', name)
    task.set_editor_property('automated', True)
    task.set_editor_property('replace_existing', True)
    task.set_editor_property('save', True)
    task.set_editor_property('options', options)
    TOOLS.import_asset_tasks([task])
    meshes = [value for value in task.get_objects() if isinstance(value, ue.StaticMesh)]
    if len(meshes) != 1:
        raise RuntimeError(f'FBX room import did not produce one mesh: {raw}')
    scene['static_asset'] = meshes[0].get_path_name()


def stage_manifest(name):
    manifest = json.loads((DATA / name).read_text(encoding='utf-8'))
    keys = ('color', 'normal', 'roughness_map', 'opacity', 'specular')
    for material in manifest.get('materials', {}).values():
        for key in keys:
            if not material.get(key):
                continue
            asset_key = 'roughness_asset' if key == 'roughness_map' else f'{key}_asset'
            material[asset_key] = texture(DATA / material[key], key).get_path_name()
    scenes = manifest.get('scenes', [])
    for scene in scenes:
        import_scene_mesh(scene)
    parts = manifest.get('parts', []) + [part for scene in scenes for part in scene['parts']]
    for part in parts:
        for key in ('file', 'volume_file'):
            if not part.get(key):
                continue
            source = DATA / part[key]
            target = STAGED / part[key]
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)
    STAGED.mkdir(parents=True, exist_ok=True)
    (STAGED / name).write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')


def stage_pose_rig():
    rig_path = DATA / 'pose' / 'rig.json'
    if not rig_path.is_file():
        raise RuntimeError('The anatomy rig is missing. Run export_pose_rig.py before cooking.')
    manifest = json.loads(rig_path.read_text(encoding='utf-8'))
    staged = STAGED / 'pose'
    staged.mkdir(parents=True, exist_ok=True)
    for part in manifest['parts'].values():
        for key in ('weights', 'volume_weights'):
            if key not in part:
                continue
            filename = Path(part[key])
            if filename.parts[:1] != ('pose',) or len(filename.parts) != 2 or filename.suffix != '.anw':
                raise RuntimeError(f'Invalid rig weights path: {filename}')
            shutil.copyfile(DATA / filename, STAGED / filename)
    shutil.copyfile(rig_path, staged / 'rig.json')


def main():
    placeholders = (swatch('White', (255, 255, 255), 'color'), swatch('Data', (255, 255, 255), 'linear'),
                    swatch('Normal', (128, 128, 255), 'normal'))
    build_surface('M_Anatomy', placeholders, masked=True)
    build_surface('M_SoftTissue', placeholders, masked=True, subsurface=True)
    build_surface('M_Skin', placeholders, masked=True, pores=skin_pore_texture(), skin_profile=build_skin_profile())
    build_surface('M_Environment', placeholders)
    build_cap()
    build_marrow_cap()
    build_lung_cap()
    build_inspection_backdrop()
    build_cut_guide('M_CutGuidePlane', .17, False)
    build_cut_guide('M_CutGuideHandle', .95, True)
    build_apartment_sky()
    stage_manifest('anatomy.json')
    stage_manifest('environments.json')
    stage_pose_rig()
    map_path = f'{ASSETS}/Viewer'
    if not LIBRARY.does_asset_exist(map_path):
        level = ue.get_editor_subsystem(ue.LevelEditorSubsystem)
        if not level.new_level(map_path, False):
            raise RuntimeError('Failed to create the viewer map')
    ue.log('ANATOMY_PREPARATION_COMPLETE')


if __name__ == '__main__':
    main()
