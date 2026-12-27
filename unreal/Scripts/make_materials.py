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
                texture=unreal.load_asset("/Engine/EngineMaterials/FlatNormal" if normal else WHITE),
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

def shared_assets():
    """What all materials read about the weather. The program fills it, see RobosimWeather.cpp."""
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    values = tools.create_asset("Weather", FOLDER, unreal.MaterialParameterCollection, unreal.MaterialParameterCollectionFactoryNew())
    vectors = []
    # Now: how wet, how much rain (both 0 to 1). CoverPlace: corner and size of the cover, metres.
    # Snow: how much lies, how much falls (both 0 to 1).
    # Fall: rain in mm/h, seconds of the world, how far the wind has come (metres, x and y).
    # Wind: m/s, and how long the shutter is open. Viewer: how fast whoever looks moves, m/s.
    for name in ("Now", "CoverPlace", "Snow", "Fall", "Wind", "Viewer"):
        v = unreal.CollectionVectorParameter()
        v.set_editor_property("parameter_name", name)
        v.set_editor_property("default_value", unreal.LinearColor(0, 0, 0, 0))
        vectors.append(v)
    values.set_editor_property("vector_parameters", vectors)
    assets.save_loaded_asset(values)
    cover = tools.create_asset("T_Cover", FOLDER, unreal.TextureRenderTarget2D, unreal.TextureRenderTargetFactoryNew())
    cover.set_editor_property("render_target_format", unreal.TextureRenderTargetFormat.RTF_R32F)
    cover.set_editor_property("size_x", 320)
    cover.set_editor_property("size_y", 320)
    cover.set_editor_property("address_x", unreal.TextureAddress.TA_CLAMP)
    cover.set_editor_property("address_y", unreal.TextureAddress.TA_CLAMP)
    assets.save_loaded_asset(cover)
    return values, cover


WEATHER, COVER = shared_assets()


def weather_inputs(material, x, y):
    out = {}
    for i, (name, parameter) in enumerate((("Now", "Now"), ("Place", "CoverPlace"), ("Snow", "Snow"))):
        out[name] = (node(material, "CollectionParameter", x, y + 100 * i, collection=WEATHER, parameter_name=parameter), "")
    out["Cover"] = (node(material, "TextureObjectParameter", x, y + 300, parameter_name="Cover", texture=COVER,
                         sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR), "")
    return out


# Whether the sky is above a place `m`, in metres.
OPEN = """float open = 1;
float2 at = (m + 0.35 * float2(N.Octave(p, 0.9, w), N.Octave(p + 7, 0.9, w)) - Place.xy) / max(Place.z, 1) * 320 - 0.5;
if (Place.z > 0 && all(at > 0) && all(at < 319))
{
    // Whether something is above it, softly between the four nearest points.
    int2 c = int2(at);
    float2 f = at - c;
    float z = P.z / 100 + 0.5;
    float4 t = float4(z > Cover.Load(int3(c, 0)).r, z > Cover.Load(int3(c + int2(1, 0), 0)).r,
                      z > Cover.Load(int3(c + int2(0, 1), 0)).r, z > Cover.Load(int3(c + 1, 0)).r);
    open = lerp(lerp(t.x, t.y, f.x), lerp(t.z, t.w, f.x), f.y);
}
"""

# How wet a place is: film, puddle, and the slope of the rings that drops make in it.
WET = NOISE + """
if (Now.x <= 0) return 0;
float3 up = normalize(V);
float2 m = P.xy / 100 + up.xy * 0.6;  // a wall is as wet as the ground before it
""" + OPEN + """float film = Now.x * open * saturate(0.55 + up.z);
float large = N.Octave(p + 3, 9, w) + 0.6 * N.Octave(p + 9, 3.3, w) + 0.35 * N.Octave(p + 5, 0.9, w) + 0.1 * N.Octave(p + 1, 0.2, w);
float edge = lerp(0.8, 0.25, Now.x);
// It gets shallow towards its edge, where the grain of the ground still shows: no line around it.
float puddle = Puddles * open * smoothstep(edge, edge + 0.6, large) * smoothstep(0.96, 0.99, up.z);
float2 rings = 0;
if (Now.y > 0 && puddle > 0 && w < 0.05)
{
    for (int k = 0; k < 3; ++k)
    {
        float2 g = p * (3.1 + 1.3 * k) + 5.3 * k, cell = floor(g);
        float age = View.GameTime * 1.7 + N.Hash(cell + 31);
        float round = floor(age);
        age -= round;
        float2 seed = cell + 17 * frac(round * 0.137);
        if (N.Hash(seed + 3) > Now.y * 1.5) continue;
        float2 d = frac(g) - 0.5 - 0.4 * (float2(N.Hash(seed + 11), N.Hash(seed + 23)) - 0.5);
        float r = length(d), front = r - 0.32 * age;
        rings += d / max(r, 1e-3) * sin(front * 80) * exp(-front * front * 500) * (1 - age);
    }
    rings *= 0.35 * saturate(0.012 / max(w, 1e-4));
}
return float4(film, puddle, rings);
"""
# How much of a place lies under snow. It holds on what looks up; a little of it in the flat places first.
SNOW = NOISE + """
if (Snow.x <= 0 || Still <= 0) return 0;
float3 up = normalize(V) * Parameters.TwoSidedSign;  // some roofs are modelled inside out
if (up.z < 0.2) return 0;
float2 m = P.xy / 100;
""" + OPEN + """
float rough = N.Octave(p + 3, 7, w) + 0.6 * N.Octave(p + 9, 1.9, w) + 0.35 * N.Octave(p + 5, 0.4, w) + 0.2 * N.Octave(p + 1, 0.07, w);
float least = lerp(1.25, 0.45, sqrt(Snow.x));
return open * smoothstep(least, least + 0.16, up.z + 0.32 * rough);
"""
# Fresh snow, with the shallow waves that wind leaves.
SNOW_NORMAL = NOISE + """
if (S <= 0) return C;
float2 e = float2(0.06, 0);
#define DRIFT(q) (0.10 * N.Octave(q, 1.3, w) + 0.030 * N.Octave(q + 5, 0.35, w) + 0.006 * N.Octave(q + 11, 0.08, w))
float2 slope = float2(DRIFT(p + e.xy) - DRIFT(p - e.xy), DRIFT(p + e.yx) - DRIFT(p - e.yx)) / (2 * e.x);
return normalize(lerp(C, normalize(FLAT), S));
"""
SNOW_COLOR = "return lerp(C, float3(0.80, 0.83, 0.87), S);"
SNOW_ROUGHNESS = "return lerp(C, 0.7, S);"


def snowed(material, x, y, still):
    return custom(material, SNOW, {"P": (node(material, "WorldPosition", x - 400, y), ""), "V": (node(material, "VertexNormalWS", x - 400, y + 100), ""),
                                   "Still": still, **weather_inputs(material, x - 400, y + 200)}, "FLOAT1", x, y)


def under_snow(material, flat, color, roughness, normal, still):
    """The same three with snow on them. `flat` is the normal of snow without waves, in the frame of the normals."""
    s = (snowed(material, 0, 2600, still), "")
    where = (node(material, "WorldPosition", 0, 2900), "")
    return ((custom(material, SNOW_COLOR, {"C": color, "S": s}, "FLOAT3", 500, 0), ""),
            (custom(material, SNOW_ROUGHNESS, {"C": roughness, "S": s}, "FLOAT1", 500, 300), ""),
            (custom(material, SNOW_NORMAL.replace("FLAT", flat), {"C": normal, "S": s, "P": where, "V": (node(material, "VertexNormalWS", 0, 3000), "")}, "FLOAT3", 500, 600), ""))


# Water darkens what soaks it up and makes everything smoother.
WET_COLOR = "return C * lerp(1.0, lerp(0.85, 0.5, saturate((R - 0.25) / 0.4) * (1 - M)), S.x) * lerp(1.0, 0.75, S.y);"
WET_ROUGHNESS = "return lerp(lerp(R, min(R, 0.2 + 0.35 * R), S.x), 0.05, S.y);"
WET_NORMAL = "return normalize(lerp(C, float3(S.zw, 1), 0.95 * S.y));"


def wet(material, x, y, puddles):
    return custom(material, WET, {"P": (node(material, "WorldPosition", x - 400, y), ""), "V": (node(material, "VertexNormalWS", x - 400, y + 100), ""),
                                  "Puddles": puddles, **weather_inputs(material, x - 400, y + 200)}, "FLOAT4", x, y)


def finish_wet(m, color, roughness, normal, metallic, puddles):
    """Connects a surface to the outputs, through the weather."""
    state = (wet(m, -300, 1700, puddles), "")
    kind = unreal.MaterialProperty
    # Tangents run every way, so the waves go along them as they come.
    out = under_snow(m, "float3(-slope, 1)", (custom(m, WET_COLOR, {"C": color, "R": roughness, "M": metallic, "S": state}, "FLOAT3", 200, 0), ""),
                (custom(m, WET_ROUGHNESS, {"R": roughness, "S": state}, "FLOAT1", 200, 300), ""),
                (custom(m, WET_NORMAL, {"C": normal, "S": state}, "FLOAT3", 200, 600), ""), puddles)
    for value, to in zip(out, (kind.MP_BASE_COLOR, kind.MP_ROUGHNESS, kind.MP_NORMAL)):
        lib.connect_material_property(value[0], "", to)


GLOW = """
if (Night <= 0 || G.r + G.g + G.b <= 0) return 0;
if (Share >= 1) return G * Night;
// Each window goes on at a moment of its own.
float on = smoothstep(0, 0.05, Share * saturate(Night * 1.3 - 0.3 * frac(R * 57.3)) - frac(R * 13.7));
float dim = 0.25 + 0.75 * frac(R * 91.7);
float3 tone = lerp(float3(1.0, 0.60, 0.28), float3(0.80, 0.88, 1.0), step(0.85, frac(R * 37.1)));
return G * tone * on * dim * (0.85 + 0.3 * frac(P.z / 300)); // the lamps hang from the ceiling
"""


def surface(name="M_Surface", paint=False):
    """paint: that of a car, clear varnish over the colour; each copy may have a colour of its own."""
    m = new_material(name)
    color = node(m, "VectorParameter", -700, 0, parameter_name="BaseColor",
                 default_value=unreal.LinearColor(0.7, 0.7, 0.7, 1))
    image = sample(m, "BaseColorMap", -700, 250)
    both = node(m, "Multiply", -300, 100)
    lib.connect_material_expressions(color, "", both, "A")
    lib.connect_material_expressions(image, "RGB", both, "B")
    if paint:
        own = node(m, "PerInstanceCustomData3Vector", -700, -200, data_index=0, const_default_value=unreal.LinearColor(1, 1, 1, 1))
        both = custom(m, "return C * O;", {"C": (both, ""), "O": (own, "")}, "FLOAT3", -100, 100)
    out = {"Color": (both, "")}
    for name, value, y in (("Metallic", 0.0, 500), ("Roughness", 0.5, 800)):
        p = node(m, "ScalarParameter", -700, y, parameter_name=name, default_value=value)
        both = node(m, "Multiply", -300, y)
        lib.connect_material_expressions(p, "", both, "A")
        lib.connect_material_expressions(sample(m, name + "Map", -700, y + 80), "R", both, "B")
        out[name] = (both, "")
    # The maps are in OpenGL style, Unreal wants green down.
    normal = custom(m, "return float3(N.x, -N.y, N.z);", {"N": (sample(m, "NormalMap", -700, 1100, True), "RGB")},
                    "FLOAT3", -300, 1100)
    lib.connect_material_property(out["Metallic"][0], "", unreal.MaterialProperty.MP_METALLIC)
    # Water stands only on what does not move.
    puddles = node(m, "ScalarParameter", -700, 1500, parameter_name="Puddles", default_value=0.0)
    finish_wet(m, out["Color"], out["Roughness"], (normal, ""), out["Metallic"], (puddles, ""))
    # Lamps and windows at night, some of the copies only; behind a window the light is stronger here, weaker there.
    glow = custom(m, GLOW, {"G": (node(m, "VectorParameter", -700, 3300, parameter_name="Glow", default_value=unreal.LinearColor(0, 0, 0, 0)), ""),
                            "Share": (node(m, "ScalarParameter", -700, 3500, parameter_name="GlowShare", default_value=1.0), ""),
                            "Night": (node(m, "ScalarParameter", -700, 3600, parameter_name="Night", default_value=0.0), ""),
                            "R": (node(m, "PerInstanceRandom", -700, 3700), ""), "P": (node(m, "WorldPosition", -700, 3800), "")}, "FLOAT3", -300, 3300)
    lib.connect_material_property(glow, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    if paint:
        m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_CLEAR_COAT)
        lib.connect_material_property(custom(m, "return 1 - S;", {"S": (snowed(m, 0, 4200, (puddles, "")), "")}, "FLOAT1", 500, 1200), "", unreal.MaterialProperty.MP_CUSTOM_DATA0)
        lib.connect_material_property(node(m, "Constant", 500, 1300, r=0.04), "", unreal.MaterialProperty.MP_CUSTOM_DATA1)
    m.set_editor_property("two_sided", True)  # robot meshes are often open shells
    m.set_editor_property("used_with_instanced_static_meshes", True)
    finish(m)


def glass():
    """What one looks through: it mirrors more and hides more the flatter one looks at it."""
    m = new_material("M_Glass")
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
    m.set_editor_property("screen_space_reflections", True)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("used_with_instanced_static_meshes", True)
    color = node(m, "VectorParameter", -700, 0, parameter_name="BaseColor", default_value=unreal.LinearColor(0.02, 0.025, 0.025, 1))
    both = node(m, "Multiply", -300, 0)
    image = sample(m, "BaseColorMap", -700, 200)
    lib.connect_material_expressions(color, "", both, "A")
    lib.connect_material_expressions(image, "RGB", both, "B")
    lib.connect_material_property(both, "", unreal.MaterialProperty.MP_BASE_COLOR)
    rough = node(m, "ScalarParameter", -700, 500, parameter_name="Roughness", default_value=0.03)
    lib.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    lib.connect_material_property(node(m, "Constant", -300, 600, r=0.6), "", unreal.MaterialProperty.MP_SPECULAR)
    edge = node(m, "Fresnel", -700, 700, exponent=5.0, base_reflect_fraction=0.04)
    hides = custom(m, "return lerp(H, 1, saturate(F));", {"H": (node(m, "ScalarParameter", -700, 600, parameter_name="Hidden", default_value=0.3), ""), "F": (edge, "")}, "FLOAT1", -300, 700)
    lib.connect_material_property(hides, "", unreal.MaterialProperty.MP_OPACITY)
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
    sky = weather_inputs(m, -900, 1100)
    tint = custom(m, "float3 green = C * T * lerp(0.48, 0.8, R) * lerp(float3(1.10, 1.0, 0.85), float3(0.92, 1.0, 1.05), frac(R * 7.31)) * (1 - 0.3 * Now.x);\n"
                     "return lerp(green, float3(0.8, 0.83, 0.87), Snow.x * smoothstep(0.1, 0.7, normalize(V).z + 0.5 * (dot(C, 0.33) - 0.2) + 0.3 * R));",
                  {"C": (image, "RGB"), "T": (color, ""), "R": (chance, ""), "Now": sky["Now"], "Snow": sky["Snow"], "V": (node(m, "VertexNormalWS", -900, 1600), "")}, "FLOAT3", -450, 100)
    lib.connect_material_property(tint, "", unreal.MaterialProperty.MP_BASE_COLOR)
    through = custom(m, "return C * float3(0.36, 0.42, 0.16);", {"C": (tint, "")}, "FLOAT3", -200, 300)
    lib.connect_material_property(through, "", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
    # Where the image is half solid, half of the pixels are drawn, others in every frame.
    # A spray seen from its edge would be a streak: it fades there.
    holes = custom(m, "float3 face = cross(ddx(P), ddy(P));\n"
                      "float turned = abs(dot(face / max(length(face), 1e-9), Eye));\n"
                      # of the four pictures of a far tree only the one that faces the eye is there, see plants.py
                      "float there = At.x > 1.7 ? smoothstep(0.86, 0.93, turned / max(length(Eye.xy), 0.2)) : smoothstep(0.18, 0.50, turned);\n"
                      "return A * 1.3 * there - InterleavedGradientNoise(Parameters.SvPosition.xy, View.StateFrameIndexMod8) + 0.333;",
                   {"A": (image, "A"), "At": (node(m, "TextureCoordinate", -900, 1950), ""), "P": (node(m, "WorldPosition", -900, 1750), ""), "Eye": (node(m, "CameraVectorWS", -900, 1850), "")}, "FLOAT1", -200, 500)
    lib.connect_material_property(holes, "", unreal.MaterialProperty.MP_OPACITY_MASK)
    # A crown takes the light as one body: its cards keep their normals seen from behind.
    m.set_editor_property("tangent_space_normal", False)
    lib.connect_material_property(node(m, "VertexNormalWS", -900, 1000), "", unreal.MaterialProperty.MP_NORMAL)
    rough = node(m, "ScalarParameter", -900, 700, parameter_name="Roughness", default_value=0.8)
    lib.connect_material_property(custom(m, "return lerp(R, 0.4, Now.x);", {"R": (rough, ""), "Now": weather_inputs(m, -900, 1400)["Now"]}, "FLOAT1", -200, 700),
                                  "", unreal.MaterialProperty.MP_ROUGHNESS)
    shine = node(m, "Constant", -900, 800, r=0.02)  # more, and leaves before a low sun turn white
    lib.connect_material_property(shine, "", unreal.MaterialProperty.MP_SPECULAR)
    finish(m)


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
    flat = node(m, "Constant3Vector", -150, 400, constant=unreal.LinearColor(0, 0, 1, 0))
    finish_wet(m, (rgb, ""), (rough, ""), (flat, ""), (node(m, "Constant", -150, 500, r=0), ""), (node(m, "Constant", -150, 600, r=1), ""))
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
    out = {}
    for code, name, extra, kind in (
            ("return C * T * D.y * lerp(1.0, 0.45, D.x);", "BaseColor", {"T": (tint, "")}, "FLOAT3"),
            ("return normalize(lerp(float3(C.x, -C.y, C.z), float3(0, 0, 1), 0.93 * D.x));", "Normal", {}, "FLOAT3"),
            ("return lerp(C.x, 0.07, D.x);", "Roughness", {}, "FLOAT1")):
        out[name] = (custom(m, code, {"C": (maps[name], "RGB"), "D": (damp, ""), **extra}, kind, -400, 0), "")
    finish_wet(m, out["BaseColor"], out["Roughness"], out["Normal"], (node(m, "Constant", -400, 500, r=0), ""), (node(m, "Constant", -400, 600, r=1), ""))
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
    dry = (node(m, "Constant", -450, 400, r=0.88), "")
    none = (node(m, "Constant", -450, 600, r=0), "")
    state = (wet(m, -450, 1700, none), "")
    out = under_snow(m, "normalize(V) + float3(-slope, 0)", (custom(m, WET_COLOR, {"C": (code, "return"), "R": dry, "M": none, "S": state}, "FLOAT3", 0, 0), ""),
                (custom(m, WET_ROUGHNESS, {"R": dry, "S": state}, "FLOAT1", 0, 300), ""), (code, "Normal"), (node(m, "Constant", -450, 800, r=1), ""))
    kind = unreal.MaterialProperty
    for value, to in zip(out, (kind.MP_BASE_COLOR, kind.MP_ROUGHNESS, kind.MP_NORMAL)):
        lib.connect_material_property(value[0], "", to)
    lib.connect_material_property(node(m, "Constant", -450, 500, r=0.25), "", unreal.MaterialProperty.MP_SPECULAR)
    finish(m)


def falling_inputs(material, x, y):
    out = {}
    for i, name in enumerate(("Fall", "Wind", "Viewer")):
        parameter = node(material, "CollectionParameter", x, y + 100 * i, collection=WEATHER, parameter_name=name)
        out[name] = (parameter, "")
    return out


# What a quad of the rain stands for. There are as many drops of each size as Marshall and Palmer
# measured (1948), and they fall as fast as Atlas found (1973). While the shutter is open a drop
# draws a line: a few centimetres long, and as faint as it is longer than the drop. The second UV
# is the drop's own number from 0 to 1 and its kind: 0 near, 1 far, 2 a splash.
DROP = """
struct Drops
{
    float size, share, weight, box;     // mm; whether it falls at all; how many it stands for; cm
    float3 falls, seen;                 // m/s through the world, and past whoever looks
    void Set(float2 K, float4 Fall, float4 Wind, float4 Viewer)
    {
        bool far = K.y > 0.5;
        box = far ? 1600 : 500;
        float least = far ? 1.7 : 0.9, quads = far ? 30000 : 90000;
        float slope = 4.1 * pow(max(Fall.x, 0.05), -0.21);
        float many = 8000 / slope * exp(-slope * least) * box * box * box * 1e-6;
        share = min(many / quads, 1);
        weight = clamp(many / quads, 1, 3);
        size = min(least - log(max(1 - K.x / share, 1e-4)) / slope, 6);
        falls = float3(Wind.xy, Wind.z - (9.65 - 10.3 * exp(-0.6 * size)));
        seen = falls - Viewer.xyz;
    }
} drop;
drop.Set(K, Fall, Wind, Viewer);
float pixel = 2 * ResolvedView.ViewSizeAndInvSize.z / ResolvedView.ViewToClip[0][0]; // radians
"""

# Below a roof nothing falls. In m, the place, and `top`, the highest surface there.
BELOW = """
float2 c = (at.xy / 100 - Place.xy) / max(Place.z, 1);
bool map = Place.z > 0 && all(c > 0.01) && all(c < 0.99);
"""

RAIN = DROP + BELOW.join(("""
if (Fall.x <= 0) return Eye - P; // snow falls at this height
if (K.y > 1.5)
{
    // Splashes: each jumps up within a tenth of a second, then another one elsewhere.
    float t = Fall.y * 9 + 71 * K.x, turn = floor(t), age = t - turn;
    float2 dice = frac(sin(float2(turn * 12.9898 + K.x * 7823.3, turn * 78.233 + K.x * 3571.7)) * 43758.5453);
    if (K.x > saturate(Fall.x / 30)) return Eye - P;
    float2 around = (frac(P.xy / 1000 + dice - Eye.xy / 900) - 0.5) * 900;
    float3 at = float3(Eye.xy + around, 0);
    """, """
    if (!map) return Eye - P;
    int2 i = int2(c * 320);
    float top = Cover.Load(int3(i, 0)).r;
    // Only where it is flat: elsewhere the map does not know the height well enough.
    float bend = abs(Cover.Load(int3(i + int2(1, 0), 0)).r - top) + abs(Cover.Load(int3(i - int2(1, 0), 0)).r - top)
               + abs(Cover.Load(int3(i + int2(0, 1), 0)).r - top) + abs(Cover.Load(int3(i - int2(0, 1), 0)).r - top);
    if (bend > 0.02 || top < -1e6) return Eye - P;
    at.z = top * 100;
    float3 d = at - Eye;
    if (d.z > 0) return Eye - P;
    float high = (0.6 + 1.6 * dice.x) * 4 * age * (1 - age);
    float wide = max((0.4 + 0.8 * dice.y) * (0.4 + 0.6 * age), 0.6 * pixel * length(d));
    return at + float3(0, 0, 1) * max(high, pixel * length(d)) * (U.y * 0.5 + 0.5) + normalize(cross(float3(0, 0, 1), d)) * U.x * wide - P;
}
if (K.x > drop.share) return Eye - P;
float3 d = (frac(P / 1000 + (float3(Fall.zw, drop.falls.z * Fall.y) * 100 - Eye) / drop.box) - 0.5) * drop.box;
float3 at = Eye + d;
""", """
if (map && at.z / 100 < Cover.Load(int3(c * 320, 0)).r) return Eye - P;
float3 along = normalize(drop.seen);
// Close drops are out of focus by the width of the pupil. No line is thinner than a pixel.
float wide = max(0.05 * sqrt(drop.size * drop.size + 9), 0.75 * pixel * length(d));
float tall = 0.5 * (length(drop.seen) * Wind.w * 100 + 0.1 * drop.size) + wide;
return at + along * U.y * tall + normalize(cross(along, d)) * U.x * wide - P;
"""))

# How much of what is behind a drop hides, the light it bends towards the viewer instead.
RAIN_SEEN = DROP + """
if (K.y > 1.5) return 0.35 * (1 - U.x * U.x) * saturate(1 - 0.5 * (U.y + 1)) * saturate(1.2 - D / 900) * saturate(0.7 / (pixel * D));
float wide = max(0.05 * sqrt(drop.size * drop.size + 9), 0.75 * pixel * D);
float trace = length(drop.seen) * Wind.w * 100 + 0.1 * drop.size;
float ends = saturate((1 - abs(U.y)) * (0.5 * trace + wide) / (2 * wide));
// Drops swing between flat and tall while they fall, some hundred times a second.
float swing = 1 + 0.35 * sin(6.28 * (U.y * (0.4 + 0.5 * frac(K.x * 91.7)) + frac(K.x * 53.3)));
float hides = 0.1 * drop.size / trace * drop.weight * 0.05 * drop.size / wide * 1.5;
return saturate(GAIN * hides * swing) * (1 - U.x * U.x) * ends * saturate((D - 25) / 50) * saturate((1 - D / (0.5 * drop.box)) * 4);
"""


def rain():
    m = new_material("M_Rain")
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_VOLUMETRIC_NON_DIRECTIONAL)
    # After the smoothing over time, which takes what is thin and quick for noise.
    m.set_editor_property("translucency_pass", unreal.MaterialTranslucencyPass.MTP_AFTER_MOTION_BLUR)
    u = (node(m, "TextureCoordinate", -900, 300, coordinate_index=0), "")
    k = (node(m, "TextureCoordinate", -900, 400, coordinate_index=1), "")
    falling = falling_inputs(m, -900, 1000)
    place = custom(m, RAIN, {"P": (node(m, "WorldPosition", -900, 0, world_position_shader_offset=unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS), ""),
                             "Eye": (node(m, "CameraPositionWS", -900, 150), ""), "U": u, "K": k, **weather_inputs(m, -900, 500), **falling},
                   "FLOAT3", -400, 200)
    lib.connect_material_property(place, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    lib.connect_material_property(node(m, "Constant", -400, 0, r=0.95), "", unreal.MaterialProperty.MP_BASE_COLOR)
    seen = custom(m, RAIN_SEEN.replace("GAIN", "1.0"), {"U": u, "K": k, "D": (node(m, "PixelDepth", -900, 900), ""), **falling}, "FLOAT1", -400, 600)
    lib.connect_material_property(seen, "", unreal.MaterialProperty.MP_OPACITY)
    finish(m)


# Flakes, as the rain above. They drift and sway, each in its own way.
FLAKES = """
float3 seed = P / 1000;
bool far = K.y > 0.5;
float box = far ? 2500 : 500;
float own = frac(K.x * 37.7), t = Fall.y;
float3 fallen = float3(Fall.zw * 100, -115 * (0.75 + 0.5 * own) * t);
float2 sway = 14 * float2(sin(t * (1.1 + own) + 40 * K.x), cos(t * (0.9 + own) + 90 * K.x));
float3 d = (frac(seed + (fallen + float3(sway, 0) - Eye) / box) - 0.5) * box;
float3 at = Eye + d;
if (K.x > Snow.y) return Eye - P;
float2 c = (at.xy / 100 - Place.xy) / max(Place.z, 1);
if (Place.z > 0 && all(c > 0) && all(c < 1) && at.z / 100 < Cover.Load(int3(c * 320, 0)).r) return Eye - P;
float size = max(lerp(0.25, 0.6, own), 0.0016 * length(d));
float3 side = normalize(cross(float3(0, 0, 1), d));
return at + size * (side * U.x + normalize(cross(d, side)) * U.y) - P;
"""


def snow():
    m = new_material("M_Snow")
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_VOLUMETRIC_NON_DIRECTIONAL)
    # After the smoothing over time, which takes what is thin and quick for noise.
    m.set_editor_property("translucency_pass", unreal.MaterialTranslucencyPass.MTP_AFTER_MOTION_BLUR)
    u = node(m, "TextureCoordinate", -900, 300, coordinate_index=0)
    k = node(m, "TextureCoordinate", -900, 400, coordinate_index=1)
    place = custom(m, FLAKES, {"P": (node(m, "WorldPosition", -900, 0, world_position_shader_offset=unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS), ""),
                               "Eye": (node(m, "CameraPositionWS", -900, 150), ""), "U": (u, ""), "K": (k, ""), **weather_inputs(m, -900, 500), **falling_inputs(m, -900, 1000)},
                   "FLOAT3", -400, 200)
    lib.connect_material_property(place, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    lib.connect_material_property(node(m, "Constant", -400, 0, r=0.95), "", unreal.MaterialProperty.MP_BASE_COLOR)
    seen = custom(m, "return 0.95 * smoothstep(1, 0.35, length(U)) * saturate((D - 30) / 60) * saturate(0.45 + 0.4 / max(0.0016 * D, 0.4));",
                  {"U": (u, ""), "D": (node(m, "PixelDepth", -900, 900), "")}, "FLOAT1", -400, 600)
    lib.connect_material_property(seen, "", unreal.MaterialProperty.MP_OPACITY)
    finish(m)


def marker(name, clear):
    """What programs draw into the scene: the colour of the marker times that of its points."""
    m = new_material(name)
    m.set_editor_property("two_sided", True)
    color = node(m, "VectorParameter", -700, 0, parameter_name="BaseColor", default_value=unreal.LinearColor(1, 1, 1, 1))
    both = custom(m, "return C.rgb * V.rgb;", {"C": (color, "RGBA"), "V": (node(m, "VertexColor", -700, 200), "")}, "FLOAT3", -300, 0)
    lib.connect_material_property(both, "", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(node(m, "Constant", -300, 300, r=0.6), "", unreal.MaterialProperty.MP_ROUGHNESS)
    if clear:
        m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
        m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
        lib.connect_material_property(color, "A", unreal.MaterialProperty.MP_OPACITY)
    finish(m)


def glow():
    """Shines by itself, as bright as its colour: lightning."""
    m = new_material("M_Glow")
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)  # it never darkens what is behind it
    m.set_editor_property("used_with_instanced_static_meshes", True)
    color = node(m, "VectorParameter", -400, 0, parameter_name="Color", default_value=unreal.LinearColor(1, 1, 1, 1))
    lib.connect_material_property(color, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(m)


def wire():
    """Only the edges of the triangles, as bright by day as by night."""
    m = new_material("M_Wire")
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    m.set_editor_property("wireframe", True)
    m.set_editor_property("two_sided", True)
    color = node(m, "VectorParameter", -700, 0, parameter_name="Color", default_value=unreal.LinearColor(0, 0.35, 1, 1))
    shown = custom(m, "return C.rgb * ResolvedView.OneOverPreExposure;", {"C": (color, "RGBA")}, "FLOAT3", -300, 0)
    lib.connect_material_property(shown, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(m)


FACE = """
float3 flat = float3((U.x - 0.5) * S.x, (U.y - 0.5) * S.y, 0);
float3 look = normalize(Eye - (P - flat));
float3 side = normalize(cross(ResolvedView.ViewUp, look));
"""

# Thick in the middle, thin and ragged at the edge; slowly boiling. Lit as if it were round.
PUFF = """
struct Value
{
    float Hash(float3 c) { c = frac(c * 0.1031); c += dot(c, c.zyx + 31.32); return frac((c.x + c.y) * c.z); }
    float At(float3 p)
    {
        float3 i = floor(p), f = frac(p);
        f = f * f * (3 - 2 * f);
        float2 e = float2(0, 1);
        return lerp(lerp(lerp(Hash(i), Hash(i + e.yxx), f.x), lerp(Hash(i + e.xyx), Hash(i + e.yyx), f.x), f.y),
                    lerp(lerp(Hash(i + e.xxy), Hash(i + e.yxy), f.x), lerp(Hash(i + e.xyy), Hash(i + e.yyy), f.x), f.y), f.z);
    }
} N;
float2 c = U * 2 - 1;
float r = length(c);
if (HasMap > 0.5) return M * C * float4(1, 1, 1, smoothstep(0, 0.35, 1 - r));
float3 p = float3(c * 1.6, A * 2.5) + S * 97;
float n = 0.55 * N.At(p) + 0.3 * N.At(p * 2.3) + 0.15 * N.At(p * 5.1);
return float4(C.rgb, C.a * 0.6 * smoothstep(0, 0.55, 1.05 - r - 0.75 * n));
"""


def puff():
    """Smoke and dust. One sheet for each puff, its values as in RobosimParticles.cpp."""
    m = new_material("M_Puff")
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("used_with_instanced_static_meshes", True)
    m.set_editor_property("tangent_space_normal", False)
    m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    value = lambda i, y: (node(m, "PerInstanceCustomData", -1300, y, data_index=i), "")
    u = (node(m, "TextureCoordinate", -1300, -100), "")
    size = (custom(m, "return float2(W, H);", {"W": value(6, 700), "H": value(7, 800)}, "FLOAT2", -1000, 750), "")
    face = {"U": u, "S": size, "Eye": (node(m, "CameraPositionWS", -1300, 100), ""),
            "P": (node(m, "WorldPosition", -1300, 0, world_position_shader_offset=unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS), "")}
    place = custom(m, FACE + "return side * (U.x - 0.5) * S.x + cross(look, side) * (0.5 - U.y) * S.y - flat;", face, "FLOAT3", -500, 300)
    lib.connect_material_property(place, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    # Every puff is turned in its own way.
    turned = (custom(m, "float s, c; sincos(S * 6.2832 + A * (S - 0.5) * 1.5, s, c); float2 d = U - 0.5; return float2(c * d.x - s * d.y, s * d.x + c * d.y) + 0.5;",
                     {"U": u, "S": value(4, 500), "A": value(5, 600)}, "FLOAT2", -900, -100), "")
    image = sample(m, "Map", -700, -300)
    lib.connect_material_expressions(turned[0], "", image, "UVs")
    color = custom(m, "return float4(R, G, B, A);", {"R": value(0, 100), "G": value(1, 200), "B": value(2, 300), "A": value(3, 400)}, "FLOAT4", -900, 200)
    look = custom(m, PUFF, {"U": turned, "M": (image, "RGBA"), "C": (color, ""), "S": value(4, 500), "A": value(5, 600),
                            "HasMap": (node(m, "ScalarParameter", -900, 100, parameter_name="HasMap", default_value=0), "")}, "FLOAT4", -400, 0)
    rgb = custom(m, "return L.rgb;", {"L": (look, "")}, "FLOAT3", -100, 0)
    lib.connect_material_property(rgb, "", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(node(m, "Constant", -100, 100, r=1), "", unreal.MaterialProperty.MP_ROUGHNESS)
    lib.connect_material_property(node(m, "Constant", -100, 150, r=0), "", unreal.MaterialProperty.MP_SPECULAR)
    # Soft where it meets something, and no wall in front of a camera that flies through.
    fade = node(m, "DepthFade", -100, 300, opacity_default=1, fade_distance_default=40)
    clear = custom(m, "return saturate(L.a) * F * saturate((D - 20) / 150);",
                   {"L": (look, ""), "F": (fade, ""), "D": (node(m, "PixelDepth", -300, 400), "")}, "FLOAT1", 100, 200)
    lib.connect_material_property(clear, "", unreal.MaterialProperty.MP_OPACITY)
    round_ = custom(m, "float2 c = U * 2 - 1; float3 look = normalize(Eye - P); float3 side = normalize(cross(ResolvedView.ViewUp, look)); return normalize(side * c.x - cross(look, side) * c.y + look * sqrt(max(1 - dot(c, c), 0.05)));",
                    {"U": u, "Eye": face["Eye"], "P": face["P"]}, "FLOAT3", -100, 500)
    lib.connect_material_property(round_, "", unreal.MaterialProperty.MP_NORMAL)
    finish(m)


puff()
glow()
wire()
marker("M_Marker", False)
marker("M_MarkerClear", True)
rain()
snow()
surface()
surface("M_Paint", paint=True)
glass()
foliage()
terrain()
ground()
ground_map()
