"""Creates the two materials that the scene builder uses. Run once in the editor:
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


def surface():
    m = new_material("M_Surface")
    color = node(m, "VectorParameter", -700, 0, parameter_name="BaseColor",
                 default_value=unreal.LinearColor(0.7, 0.7, 0.7, 1))
    image = node(m, "TextureSampleParameter2D", -700, 250, parameter_name="BaseColorMap",
                 texture=unreal.load_asset("/Engine/EngineResources/WhiteSquareTexture"))
    both = node(m, "Multiply", -300, 100)
    lib.connect_material_expressions(color, "", both, "A")
    lib.connect_material_expressions(image, "RGB", both, "B")
    lib.connect_material_property(both, "", unreal.MaterialProperty.MP_BASE_COLOR)
    for name, value, y, prop in (("Metallic", 0.0, 500, unreal.MaterialProperty.MP_METALLIC),
                                 ("Roughness", 0.5, 600, unreal.MaterialProperty.MP_ROUGHNESS)):
        p = node(m, "ScalarParameter", -300, y, parameter_name=name, default_value=value)
        lib.connect_material_property(p, "", prop)
    m.set_editor_property("two_sided", True)  # robot meshes are often open shells
    finish(m)


GROUND = """
// Concrete slabs, 4 m each, from world position in centimetres.
float2 p = P.xy / 100.0;
float2 cell = floor(p / 4.0);
float2 f = abs(frac(p / 4.0) - 0.5) * 4.0;
float w = max(fwidth(p.x), fwidth(p.y));
float joint = smoothstep(1.985 - w, 1.992 + w, max(f.x, f.y)) * saturate(0.03 / max(w, 1e-4));
float slab = frac(sin(dot(cell, float2(12.9898, 78.233))) * 43758.5453);
float shade = 0.27 + 0.035 * (slab - 0.5) + 0.07 * Large + 0.05 * Small;
float3 c = shade * float3(1.0, 0.975, 0.93);
c = lerp(c, c * 0.35, joint);
return float4(c, saturate(0.78 + 0.18 * Large - 0.1 * Small));
"""


def ground():
    m = new_material("M_Ground")
    where = node(m, "WorldPosition", -1100, 0)
    large = node(m, "Noise", -800, 150, scale=0.004, levels=5, output_min=-1.0, output_max=1.0)
    small = node(m, "Noise", -800, 400, scale=0.15, levels=3, output_min=-1.0, output_max=1.0)
    lib.connect_material_expressions(where, "", large, "")
    lib.connect_material_expressions(where, "", small, "")
    inputs = []
    for name in ("P", "Large", "Small"):
        i = unreal.CustomInput()
        i.set_editor_property("input_name", name)
        inputs.append(i)
    code = node(m, "Custom", -450, 100, code=GROUND, inputs=inputs,
                output_type=unreal.CustomMaterialOutputType.CMOT_FLOAT4)
    for source, name in ((where, "P"), (large, "Large"), (small, "Small")):
        lib.connect_material_expressions(source, "", code, name)
    rgb = node(m, "ComponentMask", -150, 0, r=True, g=True, b=True, a=False)
    rough = node(m, "ComponentMask", -150, 200, r=False, g=False, b=False, a=True)
    lib.connect_material_expressions(code, "", rgb, "")
    lib.connect_material_expressions(code, "", rough, "")
    lib.connect_material_property(rgb, "", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    finish(m)


surface()
ground()
print("robosim materials written")
