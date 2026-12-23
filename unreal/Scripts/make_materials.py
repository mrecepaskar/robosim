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
    m.set_editor_property("used_with_instanced_static_meshes", True)
    finish(m)


def foliage():
    """Leaves on cards: holes where the image is transparent, and light shines through."""
    m = new_material("M_Foliage")
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("used_with_instanced_static_meshes", True)
    color = node(m, "VectorParameter", -900, 0, parameter_name="BaseColor", default_value=unreal.LinearColor(1, 1, 1, 1))
    image = sample(m, "BaseColorMap", -900, 250)
    chance = node(m, "PerInstanceRandom", -900, 550)
    # No two plants have quite the same green.
    tint = custom(m, "return C * T * lerp(0.48, 0.8, R) * lerp(float3(1.10, 1.0, 0.85), float3(0.92, 1.0, 1.05), frac(R * 7.31));",
                  {"C": (image, "RGB"), "T": (color, ""), "R": (chance, "")}, "FLOAT3", -450, 100)
    lib.connect_material_property(tint, "", unreal.MaterialProperty.MP_BASE_COLOR)
    through = custom(m, "return C * float3(0.75, 0.85, 0.35);", {"C": (tint, "")}, "FLOAT3", -200, 300)
    lib.connect_material_property(through, "", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
    # Where the image is half solid, half of the pixels are drawn, others in every frame.
    holes = custom(m, "return A * 1.3 - InterleavedGradientNoise(Parameters.SvPosition.xy, View.StateFrameIndexMod8) + 0.333;",
                   {"A": (image, "A")}, "FLOAT1", -200, 500)
    lib.connect_material_property(holes, "", unreal.MaterialProperty.MP_OPACITY_MASK)
    # A crown takes the light as one body: its cards keep their normals seen from behind.
    m.set_editor_property("tangent_space_normal", False)
    lib.connect_material_property(node(m, "VertexNormalWS", -900, 1000), "", unreal.MaterialProperty.MP_NORMAL)
    rough = node(m, "ScalarParameter", -900, 700, parameter_name="Roughness", default_value=0.8)
    lib.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    shine = node(m, "Constant", -900, 800, r=0.08)
    lib.connect_material_property(shine, "", unreal.MaterialProperty.MP_SPECULAR)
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


# Up to four ground images by height and slope, from the three sides so that cliffs
# are not stretched, and at two scales so that the repetition does not show from the air.
TERRAIN = NOISE.replace("+ 5000.0", "+ 50000.0") + """
struct Layer
{
    float Colored;
    // Colour and normal of one image; `n` weighs the three sides.
    void Side(Texture2D C, Texture2D B, SamplerState S, float2 uv, float2 dx, float2 dy, float far, float weight, float3 right, float3 up,
        inout float3 color, inout float3 bend)
    {
        if (weight < 0.01) return;
        float3 c = C.SampleGrad(S, uv, dx, dy).rgb;
        float3 wide = C.SampleGrad(S, uv / 7.3 + 0.37, dx / 7.3, dy / 7.3).rgb;
        color += weight * lerp(c, wide, lerp(0.25, 0.75, far));
        float2 b = B.SampleGrad(S, uv, dx, dy).rg * 2 - 1;
        bend += weight * (1 - 0.7 * far) * (b.x * right + b.y * up);
    }
    void Add(Texture2D C, Texture2D B, SamplerState S, float rock, float3 photo, float3 p, float3 px, float3 py, float size, float hasNormal, float3 side, float far, float amount,
        inout float3 color, inout float3 bend)
    {
        if (amount < 0.004) return;
        float3 c = 0, b = 0;
        // Image rows run down: -y seen from above, -z on a wall.
        Side(C, B, S, p.xy / size, px.xy / size, py.xy / size, far, side.z, float3(1, 0, 0), float3(0, -1, 0), c, b);
        Side(C, B, S, float2(p.y, -p.z) / size, float2(px.y, -px.z) / size, float2(py.y, -py.z) / size, far, side.x, float3(0, 1, 0), float3(0, 0, 1), c, b);
        Side(C, B, S, float2(p.x, -p.z) / size, float2(px.x, -px.z) / size, float2(py.x, -py.z) / size, far, side.y, float3(1, 0, 0), float3(0, 0, 1), c, b);
        if (Colored > 0)
        {
            // The pattern of the image, with most of the colour of the photo. A photo from
            // above shows little of a steep wall, so there the image counts more.
            float3 mean = max(C.SampleLevel(S, 0.5, 20).rgb, 0.02);
            float3 pattern = c / mean;
            pattern = lerp(pattern, 1, rock > 0 ? 0 : 0.5 * far);
            if (rock > 0) mean = lerp(mean, dot(mean, float3(0.3, 0.6, 0.1)), 0.7);
            c = pattern * lerp(photo, mean, rock > 0 ? 0.6 : 0);
        }
        color = lerp(color, c, amount);
        bend = lerp(bend, b * hasNormal, amount);
    }
} L;
float3 q = P / 100.0;
float3 qx = ddx(q), qy = ddy(q);
float3 up = normalize(V);
float3 side = pow(abs(up), 6);
side /= side.x + side.y + side.z;
float steep = degrees(acos(saturate(up.z)));
float rough = N.Octave(p, 47, w) + 0.6 * N.Octave(p + 9, 13, w) + 0.4 * N.Octave(p + 5, 3.1, w) + 0.25 * N.Octave(p + 2, 0.7, w);
float far = saturate((D / 100.0 - 25) / 180);
float height = q.z - Base;
float3 color = 0.3, bend = 0;
L.Colored = Place.z > 0;
// With gradients: the shaders for ray hits, which a package holds too, cannot find them.
float2 across = max(Place.zw, 1);
float3 photo = L.Colored > 0 ? Photo.SampleGrad(C0Sampler, (q.xy - Place.xy) / across, qx.xy / across, qy.xy / across).rgb : 0;
#define AMOUNT(H) (H.w > 0 ? smoothstep(H.w - 7, H.w + 7, steep + 14 * rough) : smoothstep(H.y - H.z / 2, H.y + H.z / 2 + 0.01, height + rough * max(H.z, 1)))
L.Add(C0, B0, C0Sampler, H0.w, photo, q, qx, qy, H0.x, N0.r, side, far, 1, color, bend);
if (Count > 1.5) L.Add(C1, B1, C0Sampler, H1.w, photo, q, qx, qy, H1.x, N0.g, side, far, AMOUNT(H1), color, bend);
if (Count > 2.5) L.Add(C2, B2, C0Sampler, H2.w, photo, q, qx, qy, H2.x, N0.b, side, far, AMOUNT(H2), color, bend);
if (Count > 3.5) L.Add(C3, B3, C0Sampler, H3.w, photo, q, qx, qy, H3.x, N0.a, side, far, AMOUNT(H3), color, bend);
if (L.Colored <= 0) color *= 1 + 0.35 * (N.Octave(p + 80, 210, w) + 0.6 * N.Octave(p + 31, 57, w) + 0.3 * N.Octave(p + 3, 11, w));
Normal = normalize(up + bend);
return color;
"""


def terrain():
    m = new_material("M_Terrain")
    inputs = {"P": (node(m, "WorldPosition", -1100, -400), ""), "V": (node(m, "VertexNormalWS", -1100, -300), ""),
              "D": (node(m, "PixelDepth", -1100, -200), ""),
              "Base": (node(m, "ScalarParameter", -1100, -100, parameter_name="Base", default_value=0.0), ""),
              "Count": (node(m, "ScalarParameter", -1100, 0, parameter_name="Count", default_value=1.0), ""),
              # A mask of which layers have a normal image. RGBA is one pin here.
              "N0": (node(m, "VectorParameter", -1100, 100, parameter_name="HasNormal", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")}
    white = unreal.load_asset(WHITE)
    for i in range(4):
        # size, lowest height, fade, slope
        inputs[f"H{i}"] = (node(m, "VectorParameter", -1100, 200 + 100 * i, parameter_name=f"Layer{i}", default_value=unreal.LinearColor(4, 0, 0, 0)), "RGBA")
        for kind in "CB":
            inputs[f"{kind}{i}"] = (node(m, "TextureObjectParameter", -1500, 300 * i + (150 if kind == "B" else 0), parameter_name=f"{kind}{i}",
                                         texture=white, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "")
    inputs["Photo"] = (node(m, "TextureObjectParameter", -1500, 1300, parameter_name="Photo", texture=white,
                            sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "")
    inputs["Place"] = (node(m, "VectorParameter", -1100, 700, parameter_name="PhotoPlace", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
    code = custom(m, TERRAIN, inputs, "FLOAT3", -450, 0)
    extra = unreal.CustomOutput()
    extra.set_editor_property("output_name", "Normal")
    extra.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    code.set_editor_property("additional_outputs", [extra])
    m.set_editor_property("tangent_space_normal", False)
    lib.connect_material_property(code, "return", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(code, "Normal", unreal.MaterialProperty.MP_NORMAL)
    lib.connect_material_property(node(m, "Constant", -450, 400, r=0.88), "", unreal.MaterialProperty.MP_ROUGHNESS)
    lib.connect_material_property(node(m, "Constant", -450, 500, r=0.25), "", unreal.MaterialProperty.MP_SPECULAR)
    finish(m)


surface()
foliage()
terrain()
ground()
ground_map()
