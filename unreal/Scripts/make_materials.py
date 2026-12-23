"""Creates the materials that the scene builder uses. Run once in the editor:
UnrealEditor-Cmd Robosim.uproject -run=pythonscript -script=Scripts/make_materials.py
"""
import unreal

lib = unreal.MaterialEditingLibrary
assets = unreal.EditorAssetLibrary
FOLDER = "/Game/Robosim"


def new_material(name):
    path = f"{FOLDER}/{name}"
    if assets.does_asset_exist(path):
        assets.delete_asset(path)
    return unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        name, FOLDER, unreal.Material, unreal.MaterialFactoryNew())


def node(material, kind, x, y, **props):
    n = lib.create_material_expression(material, getattr(unreal, "MaterialExpression" + kind), x, y)
    for key, value in props.items():
        n.set_editor_property(key, value)
    return n


def finish(material):
    # Not compiled here: that needs a GPU. The editor does it on first use.
    assets.save_loaded_asset(material)


WHITE = "/Engine/EngineResources/WhiteSquareTexture"


def sample(material, name, x, y, normal=False):
    # At run time the maps other than the colour are given as linear images.
    kind = unreal.MaterialSamplerType
    return node(material, "TextureSampleParameter2D", x, y, parameter_name=name,
                texture=unreal.load_asset("/Engine/EngineMaterials/DefaultNormal" if normal else WHITE),
                sampler_type=kind.SAMPLERTYPE_NORMAL if normal else kind.SAMPLERTYPE_COLOR)


def custom(material, code, inputs, kind, x, y):
    slots = []
    for name in inputs:
        slot = unreal.CustomInput()
        slot.set_editor_property("input_name", name)
        slots.append(slot)
    n = node(material, "Custom", x, y, code=code, inputs=slots,
             output_type=getattr(unreal.CustomMaterialOutputType, "CMOT_" + kind))
    for name, (source, pin) in inputs.items():
        lib.connect_material_expressions(source, pin, n, name)
    return n


def surface():
    m = new_material("M_Surface")
    color = node(m, "VectorParameter", -700, 0, parameter_name="BaseColor",
                 default_value=unreal.LinearColor(0.7, 0.7, 0.7, 1))
    image = sample(m, "BaseColorMap", -700, 250)
    both = node(m, "Multiply", -300, 100)
    lib.connect_material_expressions(color, "", both, "A")
    lib.connect_material_expressions(image, "RGB", both, "B")
    lib.connect_material_property(both, "", unreal.MaterialProperty.MP_BASE_COLOR)
    for name, value, y, prop in (("Metallic", 0.0, 500, unreal.MaterialProperty.MP_METALLIC),
                                 ("Roughness", 0.5, 800, unreal.MaterialProperty.MP_ROUGHNESS)):
        p = node(m, "ScalarParameter", -700, y, parameter_name=name, default_value=value)
        both = node(m, "Multiply", -300, y)
        lib.connect_material_expressions(p, "", both, "A")
        lib.connect_material_expressions(sample(m, name + "Map", -700, y + 80), "R", both, "B")
        lib.connect_material_property(both, "", prop)
    # The maps are in OpenGL style, Unreal wants green down.
    normal = custom(m, "return float3(N.x, -N.y, N.z);", {"N": (sample(m, "NormalMap", -700, 1100, True), "RGB")},
                    "FLOAT3", -300, 1100)
    lib.connect_material_property(normal, "", unreal.MaterialProperty.MP_NORMAL)
    m.set_editor_property("two_sided", True)  # robot meshes are often open shells
    finish(m)


NOISE = """
// From world position in centimetres. Detail that is finer than a pixel fades out
// instead of flickering.
struct Value
{
    float Hash(float2 c) { c = frac(c * float2(0.1031, 0.1030)); c += dot(c, c.yx + 33.33); return frac((c.x + c.y) * c.x); }
    float At(float2 p)
    {
        float2 i = floor(p), f = frac(p);
        f = f * f * (3 - 2 * f);
        return lerp(lerp(Hash(i), Hash(i + float2(1, 0)), f.x), lerp(Hash(i + float2(0, 1)), Hash(i + 1), f.x), f.y) - 0.5;
    }
    // One octave of `size` metres, seen with pixels of `w` metres.
    float Octave(float2 p, float size, float w) { return At(p / size) * saturate(size / max(2 * w, 1e-5) - 0.5); }
} N;
float2 p = P.xy / 100.0 + 5000.0;
float w = max(length(ddx(p)), length(ddy(p)));
"""

GROUND = NOISE + """
// Concrete slabs, 4 m each.
float2 cell = floor(p / 4.0);
float2 f = abs(frac(p / 4.0) - 0.5) * 4.0;
float joint = smoothstep(1.990 - w, 1.994 + w, max(f.x, f.y)) * saturate(0.02 / max(w, 1e-4));
float slab = N.Hash(cell) - 0.5;
float stain = N.Octave(p, 2.7, w) + 0.5 * N.Octave(p + 17, 0.9, w) + 0.3 * N.Octave(p + 41, 0.31, w);
float grain = 0.6 * N.Octave(p, 0.012, w) + 0.6 * N.Octave(p + 7, 0.004, w) + 0.3 * N.Octave(p + 3, 0.05, w);
float far = N.Octave(p, 61, w) + N.Octave(p + 9, 23, w);
float shade = 0.25 * (1 + 0.10 * slab + 0.10 * stain + 0.16 * grain + 0.10 * far);
float3 c = shade * float3(1.0, 0.985, 0.95) * lerp(1.0, 0.45, joint);
return float4(c, saturate(0.82 + 0.10 * stain - 0.12 * grain));
"""


def ground():
    m = new_material("M_Ground")
    where = node(m, "WorldPosition", -1100, 0)
    code = custom(m, GROUND, {"P": (where, "")}, "FLOAT4", -450, 100)
    rgb = node(m, "ComponentMask", -150, 0, r=True, g=True, b=True, a=False)
    rough = node(m, "ComponentMask", -150, 200, r=False, g=False, b=False, a=True)
    lib.connect_material_expressions(code, "", rgb, "")
    lib.connect_material_expressions(code, "", rough, "")
    lib.connect_material_property(rgb, "", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    finish(m)


# A ground with maps of its own: large stains hide that the image repeats, and
# some places are still damp.
DAMP = NOISE + """
float large = N.Octave(p, 37, w) + 0.6 * N.Octave(p + 9, 13, w) + 0.35 * N.Octave(p + 5, 3.1, w) + 0.12 * N.Octave(p + 2, 0.6, w);
float stain = N.Octave(p + 80, 21, w) + 0.6 * N.Octave(p + 31, 5.3, w) + 0.3 * N.Octave(p + 3, 1.1, w);
return float2(smoothstep(0.22, 0.36, large), 1.0 + 0.45 * stain);
"""


def ground_map():
    m = new_material("M_GroundMap")
    where = node(m, "WorldPosition", -1500, 0)
    size = node(m, "ScalarParameter", -1500, 200, parameter_name="TileSize", default_value=4.0)
    uv = custom(m, "return P.xy / (100.0 * S);", {"P": (where, ""), "S": (size, "")}, "FLOAT2", -1250, 0)
    maps = {}
    for i, name in enumerate(("BaseColor", "Normal", "Roughness")):
        maps[name] = sample(m, name + "Map", -950, 300 * i, name == "Normal")
        lib.connect_material_expressions(uv, "", maps[name], "UVs")
    damp = custom(m, DAMP, {"P": (where, "")}, "FLOAT2", -950, 900)
    tint = node(m, "VectorParameter", -950, -250, parameter_name="BaseColor", default_value=unreal.LinearColor(1, 1, 1, 1))
    for code, name, extra, kind, prop in (
            ("return C * T * D.y * lerp(1.0, 0.45, D.x);", "BaseColor", {"T": (tint, "")}, "FLOAT3", "BASE_COLOR"),
            ("return normalize(lerp(float3(C.x, -C.y, C.z), float3(0, 0, 1), 0.93 * D.x));", "Normal", {}, "FLOAT3", "NORMAL"),
            ("return lerp(C.x, 0.07, D.x);", "Roughness", {}, "FLOAT1", "ROUGHNESS")):
        out = custom(m, code, {"C": (maps[name], "RGB"), "D": (damp, ""), **extra}, kind, -400, 0)
        lib.connect_material_property(out, "", getattr(unreal.MaterialProperty, "MP_" + prop))
    finish(m)


surface()
ground()
ground_map()
