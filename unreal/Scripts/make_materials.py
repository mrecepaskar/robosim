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

# The same for the points of a mesh, which have no neighbours.
NOISE_PLAIN = NOISE[:NOISE.index("float2 p = P.xy")]

def shared_assets():
    """What all materials read about the weather. The program fills it, see RobosimWeather.cpp."""
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    values = tools.create_asset("Weather", FOLDER, unreal.MaterialParameterCollection, unreal.MaterialParameterCollectionFactoryNew())
    vectors = []
    # Now: how wet, how much rain (both 0 to 1). CoverPlace: corner and size of the cover, metres.
    # Snow: how much lies, how much falls (both 0 to 1); after showers, when it is not the same everywhere, 1 / metres between two points of the map of the ground.
    # Fall: rain in mm/h, seconds of the world, how far the wind has come (metres, x and y).
    # Wind: m/s, and how long the shutter is open. Viewer: how fast whoever looks moves, m/s.
    # Air: seconds of the world, how far the wind has come (metres, x and y), its speed. AirBefore: the same a picture earlier.
    # Sea: the wind that raised the waves, m/s.
    # Plants: how far off they still move, metres. Grass: how much of it sleeps in winter, is dry, is fresh.
    for name in ("Now", "CoverPlace", "Snow", "Fall", "Wind", "Viewer", "Air", "AirBefore", "Plants", "Grass", "Sea"):
        v = unreal.CollectionVectorParameter()
        v.set_editor_property("parameter_name", name)
        v.set_editor_property("default_value", unreal.LinearColor(0, 0, 0, 0))
        vectors.append(v)
    values.set_editor_property("vector_parameters", vectors)
    assets.save_loaded_asset(values)
    cover = tools.create_asset("T_Cover", FOLDER, unreal.TextureRenderTarget2D, unreal.TextureRenderTargetFactoryNew())
    cover.set_editor_property("render_target_format", unreal.TextureRenderTargetFormat.RTF_R32F)
    cover.set_editor_property("size_x", 320)
    cover.set_editor_property("size_y", 320 + 128)  # and below it what lies on the ground where, see LIES
    cover.set_editor_property("address_x", unreal.TextureAddress.TA_CLAMP)
    cover.set_editor_property("address_y", unreal.TextureAddress.TA_CLAMP)
    assets.save_loaded_asset(cover)
    return values, cover


WEATHER, COVER = shared_assets()
# How wet the ground is here and how much snow lies: after showers that is a matter of the place.
LIES = """float2 all = float2(Now.x, Snow.x);
if (Snow.z <= 0) return all;
float2 at = clamp(P.xy / 100 * Snow.z + 63.5, 0, 126.999);
int2 c = int2(at);
float2 f = at - c;
float4 v = float4(Cover.Load(int3(c + int2(0, 320), 0)).r, Cover.Load(int3(c + int2(1, 320), 0)).r, Cover.Load(int3(c + int2(0, 321), 0)).r, Cover.Load(int3(c + int2(1, 321), 0)).r);
float4 water = floor(v / 256), white = v - 256 * water;
float4 part = float4((1 - f.x) * (1 - f.y), f.x * (1 - f.y), (1 - f.x) * f.y, f.x * f.y) / 255;
return min(float2(dot(water, part), dot(white, part)), all);
"""


def weather_inputs(material, x, y):
    out = {}
    for i, (name, parameter) in enumerate((("Now", "Now"), ("Place", "CoverPlace"), ("Snow", "Snow"))):
        out[name] = (node(material, "CollectionParameter", x - 500 * (i != 1), y + 100 * i, collection=WEATHER, parameter_name=parameter), "")
    out["Cover"] = (node(material, "TextureObjectParameter", x, y + 300, parameter_name="Cover", texture=COVER,
                         sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR), "")
    here = (custom(material, LIES, {"P": (node(material, "WorldPosition", x - 700, y + 300), ""), "Now": out["Now"], "Snow": out["Snow"], "Cover": out["Cover"]}, "FLOAT2", x - 300, y + 300), "")
    for i, (name, part) in enumerate((("Now", "x"), ("Snow", "y"))):
        out[name] = (custom(material, f"return float4(L.{part}, A.yzw);", {"L": here, "A": out[name]}, "FLOAT4", x - 150, y + 200 * i), "")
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
float least = lerp(1.25, 0.45, sqrt(Snow.x)) + 0.5 * (1 - Still);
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


def under_snow(material, flat, color, roughness, normal, still, sky=None):
    """The same three with snow on them. `flat` is the normal of snow without waves, in the frame of the normals.
    `sky` is how much of it trees leave to the ground: snow below them is darker and bluer."""
    s = (snowed(material, 0, 2600, still), "")
    where = (node(material, "WorldPosition", 0, 2900), "")
    white = SNOW_COLOR.replace("0.87)", "0.87) * lerp(float3(0.42, 0.47, 0.56), 1, Sky)") if sky else SNOW_COLOR
    return ((custom(material, white, {"C": color, "S": s, **({"Sky": sky} if sky else {})}, "FLOAT3", 500, 0), ""),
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


# How far the wind moves a point of a plant, centimetres. The same for wood and leaves, so that they stay together: a trunk is a spring with its
# foot in the ground. A gust bends it along the wind, and when it is over the trunk swings back, beyond where it stands in calm air, and comes to rest slowly;
# across the wind it swings less. Two Scots pines of 9.5 and 13.5 m were measured to bend by 2 to 5 cm at the middle of the crown in 4 to 8 m/s (Peltola), so what one
# sees in a light wind are the ends: the thin top, boughs that go up and down, now here, now there. Only leaves flutter.
# How often a tree swings is a matter of its height and not of the wind: 0.2 Hz at 30 m, 0.35 Hz at 10 m; measured were 0.18 to 0.25 Hz for tall beeches, 0.26 to 0.37 Hz
# for Sitka spruces, 0.26 for a sycamore, 0.34 for a silver maple. Boughs go twice as often. The gusts are waves that come along with the wind, 1600 m is their lap.
SWAY = """
float v = Air.w;
if (Sway <= 0 || v < 0.05) return 0;
float3 q = (P - B) / 100;
float away = length(P - Eye) / 100;
float near = saturate((Far.x - away) / (0.3 * max(Far.x, 1)));
if (near <= 0) return 0;
float t = Air.x, high = max(q.z, 0), reach = length(q.xy);
float2 along = Wind.xy / max(length(Wind.xy), 1e-3), across = float2(-along.y, along.x);
float2 b = (B.xy / 100 - Air.yz) * 6.28319 / 1600;
float gust = 0.45 * sin(dot(b, float2(9, 5))) + 0.35 * sin(dot(b, float2(-14, 23)) + 1) + 0.2 * sin(dot(b, float2(41, 37)) + 2);
float own = 6.28319 * frac(R * 7.77), pace = 6.28319 * 1.1 / sqrt(max(Tall, 1.5)) * lerp(0.88, 1.12, frac(R * 3.3));
float push = v * v / (1 + v * v / 900);     // a crown folds up in the storm: from 8 to 19 m/s the force grows with v to the power of 1.7
float lean = 2.2e-5 * push * (0.7 + v / 14) * pow(high, 1.6) * (1 + 0.6 * gust);     // the gusts of a storm find the tree still swinging
lean /= 1 + lean / (0.25 * max(high, 1));     // a stem gets stiffer as it bends: a tall tree stays below some 8 degrees
float air = v / (1 + v / 25) * (1 + 0.4 * gust), swell = 0.65 + 0.35 * sin(0.23 * pace * t + 3 * own);  // the swinging grows and dies away
float top = 0.0008 * air * high * pow(saturate(high / max(Tall, 1.5)), 2);
float3 o = 0;
o.xy = along * (lean * 0.65 + (0.8 * lean + top) * swell * sin(pace * t + own)) + across * (0.4 * lean + 0.6 * top) * swell * sin(1.09 * pace * t + 2 * own);
o.z = -dot(o.xy, o.xy) / (2 * max(high, 1));
float bough = 1.9 * pace * t + 0.5 * q.x + 0.4 * q.y + 0.5 * q.z + own;
float part = 0.6 + 0.4 * sin(0.4 * pace * t - 0.5 * q.x + 0.7 * q.y - 0.4 * q.z + 2 * own);
o.z += 0.008 * air * part * reach * sin(bough);
o.xy += along * 0.005 * air * part * reach * (0.3 + sin(0.83 * bough + 1));
// In a storm the boughs stream with the wind, and gusts of some 14 m run through the crown.
float2 c = (P.xy / 100 - Air.yz) * 6.28319 / 1600;
float buffet = 0.6 * sin(dot(c, float2(97, 61))) + 0.6 * sin(dot(c, float2(-58, 103)) + 1);
o.xy += along * push * reach * (4.0e-4 + 3.0e-4 * buffet) * saturate(high / 3);
o.z += push * reach * 1.2e-4 * sin(dot(c, float2(83, -71)) + own);
if (Leaf > 0 && Shade.y > 0)
{
    // Shoots that hang free stream like flags: 4 degrees from the plumb line at 3 m/s, some 50 at 19 m/s; each tress swings once in three seconds or so, its end after its top.
    float hang = Shade.y, blow = v / 16 * (1 + 0.3 * gust + 0.18 * buffet);
    float slow = 2.0 * t + 1.3 * q.x + 1.1 * q.y - 0.45 * hang + own;
    float a = atan(pow(max(blow, 0), 1.6)) * (1 + 0.28 * sin(slow) + 0.12 * sin(2.3 * slow + 2 * q.x));
    o.xy += (along * sin(a) + across * 0.22 * sin(a) * sin(0.8 * slow + 1.7 * q.y)) * hang;
    o.z += (1 - cos(a)) * hang;
}
if (Leaf > 0)
{
    o += 0.005 * air * part * sin(8 * t + 7 * q.yzx + 3 * sin(3.1 * t + 2.1 * q.zxy) + own) * saturate(3 * high);
    if (high < 3) o.xy += along * 0.035 * air * high * exp(-high) * (0.6 + 0.8 * gust + 0.5 * sin(6 * t - 2 * dot(P.xy, along) / 100));  // grass and herbs
}
return o * 100 * near;
"""


def foot(m, x, y):
    """How high a point of a plant is above its foot, centimetres, and the chance of the plant; for the pixels."""
    spaces, to = unreal.MaterialPositionTransformSource, node(m, "TransformPosition", x, y + 1000)
    to.set_editor_property("transform_source_type", spaces.TRANSFORMPOSSOURCE_INSTANCE)
    to.set_editor_property("transform_type", spaces.TRANSFORMPOSSOURCE_WORLD)
    lib.connect_material_expressions(node(m, "Constant3Vector", x - 200, y + 1000, constant=unreal.LinearColor(0, 0, 0, 0)), "", to, "")
    high = custom(m, "return P.z - B.z;", {"P": (node(m, "WorldPosition", x, y + 1100, world_position_shader_offset=unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS), ""), "B": (to, "")},
                  "FLOAT1", x + 300, y + 1000)
    over = node(m, "VertexInterpolator", x + 500, y + 1000)
    assert lib.connect_material_expressions(high, "", over, "")
    return over, node(m, "PerInstanceRandom", x + 300, y + 1200)


def sways(m, leaf, x=-900, y=5000):
    """Connects the wind to the place of a plant's points."""
    where = {"P": (node(m, "WorldPosition", x, y, world_position_shader_offset=unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS), "")}
    spaces, to = unreal.MaterialPositionTransformSource, node(m, "TransformPosition", x, y + 100)
    to.set_editor_property("transform_source_type", spaces.TRANSFORMPOSSOURCE_INSTANCE)
    to.set_editor_property("transform_type", spaces.TRANSFORMPOSSOURCE_WORLD)
    lib.connect_material_expressions(node(m, "Constant3Vector", x - 200, y + 100, constant=unreal.LinearColor(0, 0, 0, 0)), "", to, "")
    where |= {"B": (to, ""), "Eye": (node(m, "CameraPositionWS", x, y + 200), ""), "R": (node(m, "PerInstanceRandom", x, y + 300), ""),
              "Sway": (node(m, "ScalarParameter", x, y + 400, parameter_name="Sway", default_value=0.0), ""), "Leaf": (node(m, "Constant", x, y + 500, r=leaf), ""),
              "Tall": (node(m, "ScalarParameter", x, y + 550, parameter_name="Tall", default_value=15.0), ""),
              "Shade": (node(m, "TextureCoordinate", x, y + 575, coordinate_index=1), "")}
    one = lambda name, k: (node(m, "CollectionParameter", x, y + 600 + 100 * k, collection=WEATHER, parameter_name=name), "")
    now, before = (custom(m, SWAY, {**where, "Wind": one("Wind", 0), "Far": one("Plants", 3), "Air": one(name, k + 1)}, "FLOAT3", x + 400, y + 300 * k) for k, name in enumerate(("Air", "AirBefore")))
    either = node(m, "PreviousFrameSwitch", x + 700, y)     # so that the picture before is known where it was
    assert lib.connect_material_expressions(now, "", either, "Current Frame") and lib.connect_material_expressions(before, "", either, "Previous Frame")
    lib.connect_material_property(either, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)


GLOW = """
if (Night <= 0 || G.r + G.g + G.b <= 0) return 0;
if (Share >= 1) return G * Night;
// Each window goes on at a moment of its own.
float on = smoothstep(0, 0.05, Share * saturate(Night * 1.3 - 0.3 * frac(R * 57.3)) - frac(R * 13.7));
float dim = 0.25 + 0.75 * frac(R * 91.7);
float3 tone = lerp(float3(1.0, 0.60, 0.28), float3(0.80, 0.88, 1.0), step(0.85, frac(R * 37.1)));
return G * tone * on * dim * (0.85 + 0.3 * frac(P.z / 300)); // the lamps hang from the ceiling
"""


# The foot of a tree: dark with the soil that rain throws up, and above it moss, higher and thicker towards the north (+y), in patches.
FOOT = """
struct Cushions
{
    float Dice(float3 c) { c = frac(c * float3(0.1031, 0.1030, 0.0973)); c += dot(c, c.yzx + 33.33); return frac((c.x + c.y) * c.z); }
    float Of(float3 p)
    {
        float3 i = floor(p), f = frac(p);
        f = f * f * (3 - 2 * f);
        float all = 0;
        for (int k = 0; k < 8; ++k)
        {
            float3 o = float3(k & 1, (k >> 1) & 1, k >> 2), w = lerp(1 - f, f, o);
            all += w.x * w.y * w.z * Dice(i + o + 5000);
        }
        return all;
    }
} Moss;
float high = max(H, 0) / 100, chance = frac(R * 17.3);
float3 q = P / 100;
float patchy = 0.5 + 0.22 * sin(q.x * 7.1 + 2 * sin(q.z * 3.3 + q.y * 5)) + 0.18 * sin(q.y * 8.3 + q.z * 4.1) + 0.14 * sin(q.z * 13 + q.x * 17 - q.y * 11);
float north = 0.45 + 0.55 * saturate(0.5 + 0.7 * N.y);
float moss = smoothstep(0.35, 0.75, patchy + 0.75 * exp(-high / (0.35 + 1.3 * chance * north)) - 0.10) * exp(-high / (0.8 + 3.0 * chance * north)) * saturate(1.7 - 1.7 * S.x);
// A branch that lies on the floor is brown; on some there is moss, in cushions on their upper side.
if (Tall < 1.5) moss = smoothstep(0.50, 0.75, patchy + 0.5 * chance - 0.15) * saturate(2 * N.z) * saturate(1.7 - 1.7 * S.x);
float light = dot(C, float3(0.3, 0.6, 0.1)), tufts = saturate(2 * (0.55 * Moss.Of(q * 23) + 0.45 * Moss.Of(q * 71)) - 0.5);
moss *= 0.55 + 0.45 * tufts;
C = lerp(C, float3(0.055, 0.070, 0.026) * (0.35 + 0.7 * tufts + 2 * light), 0.8 * moss);
return C * lerp(1, 0.5, exp(-high / 0.13));
"""


# Grass by the time of the year; what is not green stays as it is. In winter most blades are pale straw and only the young ones between them green, in patches;
# in the heat of summer all are straw; in spring it is bright and yellowish green. `Patch`: about -1 to 1, by the place.
MEADOW = """
struct Year
{
    float3 Of(float3 c, float3 Grass, float Patch, float green)
    {
        if (Grass.x + Grass.y + Grass.z <= 0 || green <= 0) return c;
        float light = dot(c, float3(0.3, 0.6, 0.1));
        c = lerp(c, light * float3(0.86, 1.12, 0.42), 0.45 * Grass.z * green);
        float3 winter = lerp(light * float3(0.94, 1.08, 0.55), light * float3(1.30, 1.14, 0.72) * 1.15, saturate(0.50 + 0.55 * Patch));
        c = lerp(c, winter, 0.88 * Grass.x * green);
        return lerp(c, light * float3(1.55, 1.18, 0.62) * 1.25, saturate(0.62 + 0.30 * Patch) * Grass.y * green);
    }
    // How green a colour is; woods in a photo from above are too dark for grass.
    float Green(float3 c) { return smoothstep(1.0, 1.16, c.g / max(c.r, 1e-4)) * smoothstep(1.05, 1.4, c.g / max(c.b, 1e-4)) * smoothstep(0.018, 0.04, dot(c, float3(0.3, 0.6, 0.1))); }
} Yearly;
"""


def surface(name="M_Surface", paint=False, wood=False):
    """paint: that of a car, clear varnish over the colour; each copy may have a colour of its own."""
    m = new_material(name)
    m.set_editor_property("dithered_lod_transition", wood)
    color = node(m, "VectorParameter", -700, 0, parameter_name="BaseColor",
                 default_value=unreal.LinearColor(0.7, 0.7, 0.7, 1))
    image = sample(m, "BaseColorMap", -700, 250)
    both = node(m, "Multiply", -300, 100)
    lib.connect_material_expressions(color, "", both, "A")
    lib.connect_material_expressions(image, "RGB", both, "B")
    if paint:
        own = node(m, "PerInstanceCustomData3Vector", -700, -200, data_index=0, const_default_value=unreal.LinearColor(1, 1, 1, 1))
        both = custom(m, "return C * O;", {"C": (both, ""), "O": (own, "")}, "FLOAT3", -100, 100)
    if not paint and not wood:    # a lawn
        both = custom(m, MEADOW + "if (Lawn <= 0) return C;\nfloat2 q = P.xy / 100;\nreturn Yearly.Of(C, Grass, sin(q.x * 0.9 + 2 * sin(q.y * 0.53)) * 0.5 + 0.5 * sin(q.y * 2.3 + 2 * sin(q.x * 1.7)), Yearly.Green(C));",
                      {"C": (both, ""), "Lawn": (node(m, "ScalarParameter", -700, -600, parameter_name="Lawn", default_value=0.0), ""), "P": (node(m, "WorldPosition", -700, -500), ""),
                       "Grass": (node(m, "CollectionParameter", -700, -400, collection=WEATHER, parameter_name="Grass"), "")}, "FLOAT3", -100, 100)
    if wood:    # what the crown leaves of the sky, see FillMesh in RobosimWorld.cpp
        shade = node(m, "TextureCoordinate", -700, -300, coordinate_index=1)
        both = custom(m, "// The light below a crown went through leaves: it is not as blue as the sky, and among the trunks no bark is as pale as in the open.\n"
                         "float among = saturate(1.6 - D / 5000) * saturate(1.5 - 1.2 * S.x);\n"
                         "return C * lerp(float3(0.17, 0.145, 0.11), 0.70, S.x) * lerp(1, float3(0.52, 0.47, 0.38), among);",
                      {"C": (both, ""), "S": (shade, ""), "D": (node(m, "PixelDepth", -700, -400), "")}, "FLOAT3", -100, 100)
        base, chance = foot(m, -900, 5000)
        both = custom(m, FOOT, {"C": (both, ""), "Tall": (node(m, "ScalarParameter", -900, 6600, parameter_name="Tall", default_value=15.0), ""), "S": (shade, ""), "H": (base, ""), "R": (chance, ""), "N": (node(m, "VertexNormalWS", -900, 6400), ""),
                                "P": (node(m, "WorldPosition", -900, 6500), "")}, "FLOAT3", 100, 100)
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
    if wood:
        sways(m, 0)
        lib.connect_material_property(custom(m, "return lerp(0.08, 1, S.x * S.x);", {"S": (shade, "")}, "FLOAT1", 500, 1400), "", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
        lib.connect_material_property(custom(m, "return 0.10 * saturate(S.x * 1.2 - 0.1);", {"S": (shade, "")}, "FLOAT1", 500, 1500), "", unreal.MaterialProperty.MP_SPECULAR)    # nor does it mirror the sky: dull bark with a bright rim looks like glass
    m.set_editor_property("two_sided", True)  # robot meshes are often open shells
    m.set_editor_property("used_with_instanced_static_meshes", True)
    finish(m)


def swept():
    """The haze of a propeller that turns: as much of the light behind it is kept as the blades fill of each ring, see RobosimSpin.cpp."""
    m = new_material("M_Swept")
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
    m.set_editor_property("two_sided", True)
    lib.connect_material_property(node(m, "VectorParameter", -700, 0, parameter_name="BaseColor", default_value=unreal.LinearColor(0.2, 0.2, 0.2, 1)), "", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(node(m, "Constant", -300, 200, r=0.6), "", unreal.MaterialProperty.MP_ROUGHNESS)
    rings = {f"S{i}": (node(m, "VectorParameter", -700, 300 + 150 * i, parameter_name=f"Share{i}", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA") for i in range(4)}
    share = custom(m, "float s[16] = {S0.x, S0.y, S0.z, S0.w, S1.x, S1.y, S1.z, S1.w, S2.x, S2.y, S2.z, S2.w, S3.x, S3.y, S3.z, S3.w};\n"
                      "float r = length(At - 0.5) * 32, k = clamp(r - 0.5, 0, 14.999);\n"
                      "return r < 16 ? lerp(s[int(k)], s[int(k) + 1], frac(k)) * smoothstep(16, 15.6, r) : 0;",
                   {"At": (node(m, "TextureCoordinate", -700, 200), ""), **rings}, "FLOAT1", -300, 300)
    lib.connect_material_property(share, "", unreal.MaterialProperty.MP_OPACITY)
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


# The year of a tree, see rs_season in core.h. S: which leaf, near to a vein, light and cover of the bare twigs.
SEASON = """
float month = Now.w;
if (Falls.y <= 0) month = 7;            // evergreen, only flowers may come
else if (month < Leaves.x) month += 12;    // January belongs to the last year
float shift = (frac(R * 5.17) - 0.5) * 0.45;  // no two trees keep the same time
float when = month + shift;
// One of forty suffers from drought or age and turns in summer already.
bool ill = frac(R * 91.7) > 0.975 && month > 6 && when < Leaves.z;
if (ill) when = Leaves.z + 0.2 + 0.5 * frac(R * 53.3);
float texels = max(length(ddx(At)), length(ddy(At))) * 2048 * exp2(Bias);
float blur = saturate(texels / 25);  // leaves that run into one another in the picture have a mean number
float wide = lerp(0.04, 1, blur);
#define PART(from, to) saturate(((when - (from)) / max((to) - (from), 0.01) * (1 + wide) - wide * 0.5 - S.r) / wide + 0.5)
float4 C = BaseColorMap.SampleGrad(BaseColorMapSampler, At, ddx(At) * exp2(Bias), ddy(At) * exp2(Bias));
float cover = C.a;
float3 leaf = C.rgb;
if (Falls.y > 0)
{
    float open = month >= 12 ? 1 : PART(Leaves.x, Leaves.y);
    float gone = month >= 12 && when < 12 ? 1 : PART(Falls.x, Falls.y);
    gone *= lerp(step(Twig.a, S.r + 0.001), 1 - Twig.a, blur);
    float detail = dot(C.rgb, 0.333) / max(dot(BaseColorMap.SampleLevel(BaseColorMapSampler, float2(0.37, 0.5), 20).rgb, 0.333), 0.001);
    float age = when - lerp(Leaves.x, Leaves.y, S.r);
    leaf = lerp(leaf * float3(1.75, 1.45, 0.85), leaf, saturate(age / 1.1));
    // The green goes before the yellow comes: what is left of it beside yellow leaves is yellowish, not that of summer.
    leaf *= lerp(1, float3(1.45, 1.08, 0.50), saturate((when - Leaves.z + 0.5) / 0.9));
    float turn = saturate((when - lerp(Leaves.z, Leaves.w, S.r)) / 0.9);
    turn = saturate(turn * 1.7 - 0.7 * S.g * (1 - blur));       // the veins stay green longest
    turn *= 0.80 + 0.35 * frac(R * 3.77);
    if (ill) turn = min(turn, 0.10 + 0.18 * frac(R * 17.9));     // a yellowish green, seldom yellow
    float3 dry = lerp(lerp(leaf / max(detail, 0.05), Autumn0, saturate(turn * 3)), Autumn1, saturate(turn * 3 - 1));
    dry = lerp(dry, Autumn2, saturate(turn * 3 - 2) * lerp(1, 0.55, frac(S.r * 7.7) * (1 - blur)));
    leaf = lerp(leaf, dry * detail, saturate(turn * 4));
    // A wooded hill far off is one sheet without the shadow between its crowns, and there are firs among them.
    if (Sway <= 0) leaf *= lerp(1, 0.45, saturate(turn * 3));
    cover *= open * (1 - gone);
}
float3 twigs = Twig.rgb * S.b * 2;
// Bare twigs, thinner than a pixel, are a little fuller far off, or a wood in winter is a field of poles.
float bough = S.a * Thick;
float3 seen = lerp(twigs, leaf, saturate(cover / max(max(cover, bough), 0.01)));
cover = max(cover, bough);
float bloom = saturate((when - Falls.z) / 0.25) * saturate((Falls.w - when) / 0.4);
if (bloom > 0)
{
    float4 F = BloomMap.SampleGrad(BloomMapSampler, At, ddx(At) * exp2(Bias), ddy(At) * exp2(Bias));
    seen = lerp(seen, F.rgb, F.a * bloom);
    cover = max(cover, F.a * bloom);
}
return float4(seen, cover);
"""


# Which way the twigs lean: without any order, for waves would show as dots in rows from above.
TWIGS = """
struct Rough
{
    float3 Any(float3 c) { c = frac(c * float3(0.1031, 0.1030, 0.0973)); c += dot(c, c.yxz + 33.33); return frac((c.xxy + c.yxx) * c.zyx) - 0.5; }
    float3 At(float3 q)
    {
        float3 i = floor(q), f = frac(q);
        f = f * f * (3 - 2 * f);
        float3 low = lerp(lerp(Any(i), Any(i + float3(1, 0, 0)), f.x), lerp(Any(i + float3(0, 1, 0)), Any(i + float3(1, 1, 0)), f.x), f.y);
        i.z += 1;
        float3 high = lerp(lerp(Any(i), Any(i + float3(1, 0, 0)), f.x), lerp(Any(i + float3(0, 1, 0)), Any(i + float3(1, 1, 0)), f.x), f.y);
        return lerp(low, high, f.z);
    }
} Twigs;
float3 p = P / 100 + 40 * R + 5000, n = 0;
float w = length(ddx(P) + ddy(P)) / 100;
for (int k = 0; k < 4; ++k)
{
    float size = k == 0 ? 0.62 : k == 1 ? 0.27 : k == 2 ? 0.11 : 0.045;
    float seen = saturate(size / max(3 * w, 0.001) - 0.5);
    if (seen > 0) n += seen * (k == 0 ? 0.8 : k == 1 ? 1.8 : k == 2 ? 2.9 : 3.6) * Twigs.At(p / size);
}
return normalize(normalize(N) + 0.70 * n);
"""


def foliage(name="M_Foliage", seasons=False):
    """Leaves on cards: holes where the image is transparent, and light shines through. With seasons they open, turn and fall."""
    m = new_material(name)
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("used_with_instanced_static_meshes", True)
    color = node(m, "VectorParameter", -900, 0, parameter_name="BaseColor", default_value=unreal.LinearColor(1, 1, 1, 1))
    # Wooded hills far off, which do not sway, are many trees in one mesh: they take the middle.
    chance = custom(m, "return Sway > 0 ? R : 0.5;", {"R": (node(m, "PerInstanceRandom", -1100, 550), ""), "Sway": (node(m, "ScalarParameter", -1100, 650, parameter_name="Sway", default_value=0.0), "")}, "FLOAT1", -900, 550)
    # The smaller copies of twigs, leaves and needles run together into blots like single pale leaves, a metre wide. So larger ones are taken, and the many samples
    # of a pixel over time smooth them. In the window, whose reach is smaller, this is done less: it costs speed.
    # A copy with less than 32 pixels to a twig holds no twigs any more: with it a crown fades away in the distance until only the trunk is left. None of those is taken.
    bias = custom(m, "float best = saturate((Far.x - 150) / 100), copy = log2(max(max(length(ddx(At)), length(ddy(At))) * 2048, 0.001));\n"
                     "return min(lerp(-1, -3, best) * saturate(1.6 - D / lerp(9000, 25000, best)), 4 - copy);",
                  {"At": (node(m, "TextureCoordinate", -1800, 200), ""), "D": (node(m, "PixelDepth", -1800, 300), ""), "Far": (node(m, "CollectionParameter", -1800, 400, collection=WEATHER, parameter_name="Plants"), "")}, "FLOAT1", -1650, 300)

    def finer(image):
        image.set_editor_property("mip_value_mode", unreal.TextureMipValueMode.TMVM_MIP_BIAS)
        if not lib.connect_material_expressions(bias, "", image, "MipBias"):
            raise RuntimeError("no pin MipBias")
        return image

    if seasons:
        white = unreal.load_asset(WHITE)
        kinds = unreal.MaterialSamplerType
        numbers = finer(sample(m, "SeasonMap", -1500, 200))
        thick = custom(m, "return 1 + 0.28 * saturate((Far.x - 150) / 100) * smoothstep(4000, 20000, D);",
                       {"D": (node(m, "PixelDepth", -1800, 600), ""), "Far": (node(m, "CollectionParameter", -1800, 700, collection=WEATHER, parameter_name="Plants"), "")}, "FLOAT1", -1650, 600)
        inputs = {"At": (node(m, "TextureCoordinate", -1500, 0), ""), "R": (chance, ""), "Now": weather_inputs(m, -1500, 1500)["Now"], "S": (numbers, "RGBA"), "Bias": (bias, ""), "Thick": (thick, ""), "Sway": (node(m, "ScalarParameter", -1500, 300, parameter_name="Sway", default_value=0.0), "")}
        for i, one in enumerate(("BaseColorMap", "BloomMap")):
            inputs[one] = (node(m, "TextureObjectParameter", -1500, 400 + 150 * i, parameter_name=one, texture=white, sampler_type=kinds.SAMPLERTYPE_COLOR), "")
        for i, one in enumerate(("Leaves", "Falls", "Autumn0", "Autumn1", "Autumn2", "Twig")):
            inputs[one] = (node(m, "VectorParameter", -1500, 700 + 100 * i, parameter_name=one, default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
        whole = custom(m, SEASON, inputs, "FLOAT4", -1200, 300)
        rgb, cover = (custom(m, f"return X.{part};", {"X": (whole, "")}, kind, -1000, 250 + 100 * i) for i, (part, kind) in enumerate((("rgb", "FLOAT3"), ("a", "FLOAT1"))))
        colour_pin, cover_pin = (rgb, ""), (cover, "")
    else:
        image = sample(m, "BaseColorMap", -900, 250)
        finer(image)
        colour_pin, cover_pin = (image, "RGB"), (image, "A")
    # No two plants have quite the same green: some are bluer, some yellower, some darker. Inside a crown there is less light.
    sky = weather_inputs(m, -900, 1100)
    shade = node(m, "TextureCoordinate", -900, 2050, coordinate_index=1)
    # Who stands below a crown sees the light that comes through its leaves, who flies above it the shadow between them.
    eye = node(m, "CameraVectorWS", -900, 2450)
    below = (custom(m, "return smoothstep(0.30, -0.22, E.z);", {"E": (eye, "")}, "FLOAT1", -450, 2450), "")
    # Needles in the sun are yellowish green, those of a silvery tree are not.
    warm, cool = ("float3(1.24, 1.0, 0.46)", "float3(0.72, 0.95, 1.02)") if seasons else ("lerp(1, float3(1.40, 1.05, 0.48), Yellow)", "lerp(1, float3(0.94, 1.0, 0.98), Yellow)")
    tint = custom(m, ("" if seasons else MEADOW) + "float b = frac(R * 23.7);\n"
                     # The soil makes the greens of a slope yellower or bluer than those of the next.
                     "float2 g = P.xy / 100 / 31;\n"
                     "float soil = 0.5 * sin(g.x + 1.6 * sin(g.y * 0.63)) + 0.5 * sin(g.y * 1.17 + 1.8 * sin(g.x * 0.71 + 2));\n"
                     "float a = saturate(frac(R * 7.31) + 0.22 * soil);\n"
                     "float Yellow = saturate(2 * (C.g - C.b) / max(C.g, 0.01));\n"
                     # Among the trunks nearly all light went through leaves; from the air it is that of the sky.
                     "float among = B * saturate(1.6 - D / 5000) * saturate(6 * (C.g / max(C.r, 1e-4) - 1));\n"
                     # The green of whole crowns is dull, the yellow and red of autumn is not; a single tree that turns in summer is pale.
                     "float autumn = 0.85 * smoothstep(9.0, 10.0, Now.w) * saturate(4 * (C.r / max(C.g, 1e-4) - 0.85)) * saturate(2.5 * (1 - C.b / max(C.r, 1e-4)) - 1);\n"
                     + ("" if seasons else "if (Tall < 1.3) C = Yearly.Of(C, Grass, 2 * frac(R * 41.3) - 1 + 0.5 * soil, saturate(8 * (C.g / max(C.r, 1e-4) - 1)));\n") +
                     "float3 green = C * T * lerp(0.42, 1.04, b) * lerp(" + warm + ", " + cool + ", a) * lerp(lerp(0.17, 0.32, B), 1.22, pow(Shade.x, 1.8));\n"
                     # and no two boughs
                     "float3 q = P / 100 * 6.283 / 1.1 + 40 * R;\n"
                     "float bough = 0.6 * sin(q.x + 1.7 * sin(q.y * 0.61 + q.z * 0.37)) + 0.6 * sin(q.y * 1.13 + 1.9 * sin(q.z * 0.71 + q.x * 0.43)) + 0.5 * sin(q.z * 1.31 + 1.5 * sin(q.x * 0.83));\n"
                     "green *= (1 + 0.12 * bough) * (1 + bough * float3(0.10, 0, -0.14));\n"
                     "green = lerp(dot(green, float3(0.3, 0.59, 0.11)), green, " + ("lerp(lerp(lerp(0.40, 0.52, B), 0.76, Shade.x) + 0.17 * among, 1.05, autumn)) * 0.80" if seasons else "(lerp(lerp(0.42, 0.58, B), 0.93, Shade.x) + 0.06 * among)) * 0.61") + " * (1 - 0.3 * Now.x);\n"
                     "green.r *= lerp(0.95, 1, saturate(4 * (C.r / max(C.g, 1e-4) - 0.85)));\n"      # measured against five real drone films
                     # Who stands alone on dry ground has pale, olive leaves: dust, hairs and wax, and warm light from the bare ground below. Models say it with a roughness above 0.8.
                     "green *= lerp(1, float3(2.9, 2.5, 1.25), saturate((Rough - 0.8) / 0.15));\n"
                     "green *= lerp(1, float3(1.12, 1.0, 0.60), max(B * (1 - Shade.x), 0.35 * among));\n"      # below the crowns it went through leaves: it is not as blue as the sky
                     + ("" if seasons else "float dead = saturate(5 * (C.r / max(C.g, 0.01) - 1));\n"      # its bare grey twigs shade each other less than needles do
                          "green *= lerp(frac(R * 91.7) > 0.98 ? float3(1.9, 1.4, 0.8) : 1, lerp(3.0, 1.5, saturate(2 * (C.r / max(C.g, 0.01) - 1.2))) * lerp(0.6, 1, saturate(D / 9000)), dead);\n") +     # a conifer that is dying is yellow first
                     # Snow lies in cushions as large as a bough on what looks up and out of the crown; on bare twigs there is only a thin line of it.
                     ("float bare = saturate(8 * (C.r / max(C.g, 0.01) - 0.88));\n" if seasons else "float twig = saturate(14 * (C.r / max(C.g, 0.01) - 1.01)), bare = 0.5 * twig;\n") +
                     "float3 u = q / 2.6;\n"
                     "float cushion = 0.6 * sin(u.x + 1.5 * sin(u.y * 0.67 + u.z * 0.41)) + 0.6 * sin(u.y * 1.09 + 1.6 * sin(u.z * 0.59 + u.x * 0.47)) + 0.4 * sin(u.z * 1.27 + 1.4 * sin(u.x * 0.79));\n"
                     "float lies = smoothstep(-0.55, 0.75, normalize(V).z + 0.10 * bough + 0.40 * cushion + 0.35 * (Shade.x - 0.6)) * lerp(0.92, 0.38, bare);\n"
                     # Near by one sees that it lies on a twig in pieces, with bark between them; evenly pale twigs would look cut out of paper.
                     "float3 k = P * 6.283 / 11 + 30 * R;\n"
                     "float piece = 0.5 * sin(k.x + 1.7 * sin(k.y * 0.61 + k.z * 0.4)) + 0.5 * sin(k.y * 1.13 + 1.9 * sin(k.z * 0.71 + k.x * 0.4)) + 0.4 * sin(k.z * 1.31 + 1.5 * sin(k.x * 0.83));\n"
                     "lies = lerp(lies, smoothstep(0.15, 0.50, piece) * saturate(2 * lies), " + ("bare" if seasons else "twig") + " * saturate(1.5 - D / 1500));\n"
                     # Below a closed sky only this gives a white crown its shape: the snow between and below the boughs is blue-grey,
                     # and rime makes the needles beside it grey, not black.
                     "float high = saturate(0.55 + 0.45 * normalize(V).z + 0.06 * bough + 0.34 * cushion) * lerp(0.22, 1, smoothstep(0.15, 0.95, Shade.x));\n"
                     "float3 white = float3(0.8, 0.83, 0.87) * lerp(float3(0.20, 0.24, 0.32), 1, high);\n"
                     "green = lerp(green, float3(0.30, 0.33, 0.38) * lerp(0.35, 1, Shade.x), 0.68 * Snow.x * (1 - bare));\n"
                     "return lerp(green, white, Snow.x * lies);",
                  {**({} if seasons else {"Grass": (node(m, "CollectionParameter", -900, 2750, collection=WEATHER, parameter_name="Grass"), ""), "Tall": (node(m, "ScalarParameter", -900, 2850, parameter_name="Tall", default_value=15.0), "")}),
                   "Rough": (node(m, "ScalarParameter", -900, 2950, parameter_name="Roughness", default_value=0.8), ""), "C": colour_pin, "B": below, "T": (color, ""), "R": (chance, ""), "Now": sky["Now"], "Snow": sky["Snow"], "V": (node(m, "VertexNormalWS", -900, 1600), ""), "Shade": (shade, ""), "P": (node(m, "WorldPosition", -900, 2250), ""), "D": (node(m, "PixelDepth", -900, 2650), "")}, "FLOAT3", -450, 100)
    lib.connect_material_property(tint, "", unreal.MaterialProperty.MP_BASE_COLOR)
    through = custom(m, "return C * lerp(lerp(float3(0.33, 0.38, 0.07), " + ("float3(2.2, 2.0, 0.6)" if seasons else "float3(0.9, 0.85, 0.3)") + ", B * saturate(6 * (C.g / max(C.r, 1e-4) - 1))),      // not through dead twigs\n"
                      "                0.3, saturate(8 * (C.b / max(C.g, 1e-4) - 0.9)));      // and white through snow", {"C": (tint, ""), "B": below}, "FLOAT3", -200, 300)
    lib.connect_material_property(through, "", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
    lib.connect_material_property(custom(m, "return lerp(lerp(0.10, 0.55, B), 1, Shade.x * Shade.x);", {"Shade": (shade, ""), "B": below}, "FLOAT1", -200, 400), "", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    # Where the image is half solid, half of the pixels are drawn, others in every frame.
    # A spray seen from its edge would be a streak: it fades there. Wooded hills far away, which are no spray, do not sway either.
    holes = custom(m, "float3 face = cross(ddx(P), ddy(P));\n"
                      "float turned = abs(dot(face / max(length(face), 1e-9), Eye));\n"
                      "float there = Sway <= 0 ? 1 : smoothstep(0.10, 0.36, turned);\n"
                      # Needles are drawn by a few of the many moments of a pixel only; the eye takes a crown of them for thinner than it is near by. So they become a little fuller,
                      # where the whole tree is drawn that far: in films and training data.
                      "return A * " + ("1.3" if seasons else "1.2 * (1 + 0.5 * saturate((Far.x - 150) / 100) * smoothstep(4000, 20000, D) * (1 - smoothstep(55000, 70000, D)))") + " * there - lerp(0.5, InterleavedGradientNoise(Parameters.SvPosition.xy, View.StateFrameIndexMod8), 0.25) + 0.333;",
                   {"A": cover_pin, "Far": (node(m, "CollectionParameter", -900, 2450, collection=WEATHER, parameter_name="Plants"), ""), "D": (node(m, "PixelDepth", -900, 2550), ""), "Sway": (node(m, "ScalarParameter", -900, 2350, parameter_name="Sway", default_value=0.0), ""), "P": (node(m, "WorldPosition", -900, 1750), ""), "Eye": (node(m, "CameraVectorWS", -900, 1850), "")}, "FLOAT1", -200, 500)
    lib.connect_material_property(holes, "", unreal.MaterialProperty.MP_OPACITY_MASK)
    m.set_editor_property("dithered_lod_transition", True)     # a tree goes over into its simpler mesh, it does not jump
    # A crown takes the light as one body: its cards keep their normals seen from behind.
    m.set_editor_property("tangent_space_normal", False)
    # Twigs of a hand's breadth to an arm's length lean every way; far away, where they are smaller than a pixel, only the crown is left.
    lean = custom(m, TWIGS,
                  {"P": (node(m, "WorldPosition", -900, 2150), ""), "R": (chance, ""), "N": (node(m, "VertexNormalWS", -900, 1000), "")}, "FLOAT3", -450, 1000)
    lib.connect_material_property(lean, "", unreal.MaterialProperty.MP_NORMAL)
    rough = node(m, "ScalarParameter", -900, 700, parameter_name="Roughness", default_value=0.8)
    lib.connect_material_property(custom(m, "return lerp(0.72 * R, 0.4, Now.x);", {"R": (rough, ""), "Now": weather_inputs(m, -900, 1400)["Now"]}, "FLOAT1", -200, 700),
                                  "", unreal.MaterialProperty.MP_ROUGHNESS)
    # The wax of a leaf mirrors a little of the sky, which takes colour out of the green; more, and leaves before a low sun turn white.
    # Far off the leaves of a crown shadow each other's mirrors: what is left would be a white column before the sun.
    shine = custom(m, "return " + ("0.06" if seasons else "0.03") + " * Shade.x * (1 - 0.7 * B) * saturate(1.3 - D / 7000);", {"Shade": (shade, ""), "B": below, "D": (node(m, "PixelDepth", -900, 1500), "")}, "FLOAT1", -200, 800)
    lib.connect_material_property(shine, "", unreal.MaterialProperty.MP_SPECULAR)
    sways(m, 1)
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
TERRAIN = NOISE.replace("+ 5000.0", "+ 50000.0") + MEADOW + """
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
// Fallen leaves, four deep, each with a colour, a tilt and a dark gap below its edge. Those smaller than a pixel leave their mean.
struct Litter
{
    float2 Two(float2 c) { float3 a = frac(c.xyx * float3(0.1031, 0.1030, 0.0973)); a += dot(a, a.yzx + 33.33); return frac((a.xx + a.yz) * a.zy); }
    float3 Lie(float2 p, float3 up, float w, float share, inout float3 bend)
    {
        float seen = saturate(0.062 / max(w, 1e-5) - 0.6);
        if (seen <= 0) return 1;
        float3 color = 0.35;
        float2 lean = 0;
        for (int k = 0; k < 4; ++k)
        {
            float2 down = mul(float2x2(cos(k * 1.3), -sin(k * 1.3), sin(k * 1.3), cos(k * 1.3)), up.xy / max(length(up.xy), 1e-3));
            float2 at = mul(float2x2(cos(k * 1.3), -sin(k * 1.3), sin(k * 1.3), cos(k * 1.3)), p + 31.7 * k) / 0.062, cell = floor(at);
            for (int j = 0; j < 9; ++j)
            {
                float2 c = cell + float2(j % 3, j / 3) - 1, r = Two(c + 91 * k), s = Two(c + 91 * k + 47);
                float2 d = at - c - r;
                d += down * dot(d, down) * (1 / max(up.z, 0.35) - 1);     // on a slope they keep their size
                float turn = 6.2832 * s.x, size = 0.24 + 0.46 * s.y;
                d = float2(d.x * cos(turn) + d.y * sin(turn), d.y * cos(turn) - d.x * sin(turn)) / size;
                float wide = 0.62 * (1 - d.x * d.x) * (1 + 0.35 * d.x);     // half of its width there
                float in_ = wide - abs(d.y);
                if (abs(d.x) > 1.12 || in_ < -0.16) continue;
                if (in_ < 0 || abs(d.x) > 1) { color *= 0.72; continue; }   // its shadow
                float kind = frac(s.x * 7.7 + r.y * 3.1);
                color = lerp(float3(0.55, 0.50, 0.50), float3(1.65, 1.60, 1.45), kind * kind) * (1 - 0.35 * smoothstep(0.06, 0.0, abs(d.y))) * (0.86 + 0.28 * r.x);
                lean = (s - 0.5) * 1.1 + float2(-sin(turn), cos(turn)) * sign(d.y) * 0.25;
            }
        }
        bend = lerp(bend, float3(lean, 0), 0.8 * seen * share);
        return lerp(0.78, color, seen);
    }
} Fallen;
// A meadow: tufts of a hand's breadth to a metre, each a cushion with a light and a dark side, a dark foot and a green of its own; between them
// herbs, dry stalks and bare spots. What is smaller than a pixel leaves its mean.
struct Meadow
{
    float2 Two(float2 c) { float3 a = frac(c.xyx * float3(0.1031, 0.1030, 0.0973)); a += dot(a, a.yzx + 33.33); return frac((a.xx + a.yz) * a.zy); }
    float3 Grow(float2 p, float w, inout float3 bend)
    {
        float3 color = 1;
        for (int k = 0; k < 3; ++k)
        {
            float size = k == 0 ? 1.15 : k == 1 ? 0.42 : 0.15, seen = saturate(size / max(2.2 * w, 1e-4) - 0.6);
            if (seen <= 0) continue;
            float2 at = mul(float2x2(cos(k + 0.4), -sin(k + 0.4), sin(k + 0.4), cos(k + 0.4)), p) / size, cell = floor(at);
            at += 0.13 * sin(at.yx * 5.1 + 2 * sin(at * 2.3 + k));                    // no round ones
            float first = 9, second = 9;
            float2 to = 0, kind = 0;
            for (int j = 0; j < 9; ++j)
            {
                float2 c = cell + float2(j % 3, j / 3) - 1, r = Two(c + 57 * k), d = at - c - r;
                float far = length(d) * (0.8 + 0.5 * frac(r.x * 9.7));
                if (far < first) second = first, first = far, to = d, kind = Two(c + 57 * k + 23);
                else second = min(second, far);
            }
            float foot = smoothstep(0.0, 0.32, second - first);
            float3 green = lerp(float3(1.22, 1.06, 0.80), float3(0.72, 0.96, 0.84), kind.x) * lerp(0.76, 1.24, kind.y);
            if (kind.x > 0.93) green = float3(1.55, 1.35, 1.15);                // dry
            color *= lerp(1, green * lerp(0.62, 1.10, foot), seen * (k == 2 ? 0.6 : 0.8));
            float2 lean = mul(to, float2x2(cos(k + 0.4), -sin(k + 0.4), sin(k + 0.4), cos(k + 0.4)));
            bend += float3(lean * (k == 0 ? 0.08 : k == 1 ? 0.18 : 0.45) * foot * seen, 0);
        }
        return color;
    }
} Turf;
float3 q = P / 100.0;
float3 qx = ddx(q), qy = ddy(q);
float2 across = max(Place.zw, 1);
// The lie of the land from a picture: the same from near and from far, where its mesh is coarse. Slopes to the east and to the south.
float3 up = normalize(V);
if (ReliefPlace.z > 0)
{
    float2 falls = Relief.SampleGrad(C0Sampler, (q.xy - ReliefPlace.xy) / ReliefPlace.zw, qx.xy / ReliefPlace.zw, qy.xy / ReliefPlace.zw).rg;
    up = normalize(float3(falls, 1));
}
float3 side = pow(abs(up), 6);
side /= side.x + side.y + side.z;
float steep = degrees(acos(saturate(up.z)));
float rough = N.Octave(p, 47, w) + 0.6 * N.Octave(p + 9, 13, w) + 0.4 * N.Octave(p + 5, 3.1, w) + 0.25 * N.Octave(p + 2, 0.7, w);
float far = saturate((D / 100.0 - 25) / 180);
float height = q.z - Base;
float3 color = 0.3, bend = 0;
Sky = 1; Pool = 0; Holds = 1;
L.Colored = Place.z > 0;
// With gradients: the shaders for ray hits, which a package holds too, cannot find them.
float4 aerial = L.Colored > 0 ? Photo.SampleGrad(C0Sampler, (q.xy - Place.xy) / across, qx.xy / across, qy.xy / across) : float4(0, 0, 0, 1);
float3 photo = aerial.rgb;
#define AMOUNT(H) (H.w > 0 ? smoothstep(H.w - 7, H.w + 7, steep + 14 * rough) : smoothstep(H.y - H.z / 2, H.y + H.z / 2 + 0.01, height + rough * max(H.z, 1)))
L.Add(C0, B0, C0Sampler, H0.w, photo, q, qx, qy, H0.x, N0.r, side, far, 1, color, bend);
if (Count > 1.5) L.Add(C1, B1, C0Sampler, H1.w, photo, q, qx, qy, H1.x, N0.g, side, far, AMOUNT(H1), color, bend);
if (Count > 2.5) L.Add(C2, B2, C0Sampler, H2.w, photo, q, qx, qy, H2.x, N0.b, side, far, AMOUNT(H2), color, bend);
if (Count > 3.5) L.Add(C3, B3, C0Sampler, H3.w, photo, q, qx, qy, H3.x, N0.a, side, far, AMOUNT(H3), color, bend);
float wood = 1 - aerial.a;  // half transparent is the photo under trees, clear where leaves fall as well
Sky = 1 - 0.88 * smoothstep(0.28, 0.5, wood);
if (wood > 0.01)
{
    float grain = saturate(4 * wood);
    wood = saturate(2 * wood - 1);  // meadows have grain, but no leaves
    float small = N.Octave(p + 21, 1.9, w) + 0.8 * N.Octave(p + 33, 0.63, w) + 0.6 * N.Octave(p + 2, 0.21, w) + 0.4 * N.Octave(p + 12, 0.07, w);
    float month = Now.w;
    float fresh = smoothstep(10.2, 11.5, month);     // on what is left of the last year
    float lies = month > 7 ? lerp(0.65, 1, fresh) : 1 - 0.35 * smoothstep(3.6, 5.6, month);
    float3 fallen = lerp(float3(0.112, 0.088, 0.064), lerp(float3(0.150, 0.078, 0.030), float3(0.285, 0.165, 0.050), saturate(0.5 + 0.7 * N.Octave(p + 71, 0.9, w) + 0.5 * N.Octave(p + 77, 7, w))), fresh);
    fallen *= Fallen.Lie(p, up, sqrt(length(ddx(p)) * length(ddy(p))), saturate(wood * lies), bend);
    // Leaves drift together in hollows and behind roots; elsewhere last year's lie dark and damp, or mould shows.
    float drift = N.Octave(p + 83, 2.6, w) + 0.7 * N.Octave(p + 87, 0.8, w) + 0.5 * N.Octave(p + 89, 0.27, w);
    fallen *= lerp(float3(0.50, 0.46, 0.44), float3(1.22, 1.20, 1.14), smoothstep(-0.55, 0.60, drift));
    float moss = smoothstep(0.05, 0.7, N.Octave(p + 60, 5.3, w) + 0.5 * N.Octave(p + 64, 1.3, w));
    color = lerp(color, dot(color, 0.333) * float3(0.80, 1.35, 0.50), 0.55 * moss * wood);
    color = lerp(color, fallen, saturate(1.6 * wood * lies - 0.35 * moss - 0.25 * saturate(small)));
    float open = 1 - wood;
    small += open * (0.5 * small + 0.9 * N.Octave(p + 5, 0.11, 0.6 * w) + 0.8 * N.Octave(p + 8, 0.035, 0.6 * w));    // tussocks and blades
    float late = max(smoothstep(8.5, 11, month), 1 - smoothstep(2.5, 4.5, month));     // a meadow is pale and brownish from autumn to spring
    color = lerp(color, dot(color, float3(0.3, 0.6, 0.1)) * float3(1.12, 1.0, 0.55), 0.6 * late * open * grain);
    color *= lerp(1, exp(0.42 * small - 0.1), grain);
    color *= lerp(1, Turf.Grow(p, w, bend), open * grain * saturate(1.2 * Sky));
    // That light went through leaves; an eye among the trunks finds the floor dark brown, not as pale as from the air.
    color *= lerp(lerp(float3(0.40, 0.31, 0.20), float3(0.62, 0.55, 0.42), saturate(D / 5000 - 0.6)), 1, Sky);
}
if (L.Colored <= 0) color *= 1 + 0.35 * (N.Octave(p + 80, 210, w) + 0.6 * N.Octave(p + 31, 57, w) + 0.3 * N.Octave(p + 3, 11, w));
color = Yearly.Of(color, Grass, N.Octave(p + 61, 9, w) + 0.7 * N.Octave(p + 47, 2.3, w) + 0.5 * N.Octave(p + 19, 0.6, w), Yearly.Green(color));
Normal = normalize(up + bend);
return color;
"""

def pictures():
    """Stands in for the images of the crops until a ground brings its own."""
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    made = tools.create_asset("T_Crops", FOLDER, unreal.Texture2DArray, unreal.Texture2DArrayFactory())
    made.set_editor_property("source_textures", [unreal.load_asset(WHITE)])
    assets.save_loaded_asset(made)
    return made


# What grows and lies on a ground, see docs/grounds.md and scripts/assets/fields.py. The images of a crop hold 4 m seen from above;
# where wheels ran, how the rows turn at the ends, how high it stands and what lies in the shade is worked out here.
FIELD = """
struct Crops
{
    // of the field at a place
    // state: 0 a crop, 1 stubble, 2 bare soil, 3 ridges, 4 what nature laid out: meadow, steppe, rock
    float id, last, edge, state, tall, layer, lines, gauge, wheel, lodged, uneven, worn, weeds, row, gap, size, soft, wind, detail, pool, swath, proud, turf, drawn;
    float2 middle; float turn, Now;     // the half month, 0 to 23
    float2 at, along;   // metres in its own frame, first along the rows; and where the rows run
    float3 tint, soil;
    // what stands there
    float high, rut, flat, heap, round_field;    // share of the full height; wheel marks; lying; straw in a swath
    // what machines have done today, near the pixel: strips from xy to zw, half as wide as .x, that are stubble (1) or soil (2) now
    float4 way[4]; float2 done[4]; int near; float made, lane;
    float2 lean;

    float Hash(float2 c) { c = frac(c * float2(0.1031, 0.1030)); c += dot(c, c.yx + 33.33); return frac((c.x + c.y) * c.x); }
    float Wave(float2 p)
    {
        float2 i = floor(p), f = frac(p);
        f = f * f * (3 - 2 * f);
        return lerp(lerp(Hash(i), Hash(i + float2(1, 0)), f.x), lerp(Hash(i + float2(0, 1)), Hash(i + 1), f.x), f.y) - 0.5;
    }
    float Number(float4 m) { return round(m.r * 255) + 256 * (round((1 - m.a) * 255) % 4); }     // of a field; alpha counts down: two bits of the number, six of the verge
    float Two(float2 v) { v = round(v * 255); return (v.x * 256 + v.y) / 65535; }

    void Near(Texture2D Strips, int count, float2 p, float within)
    {
        near = 0; made = 0; lane = 0;
        for (int i = 0; i < count; ++i)
        {
            float4 a = Strips.Load(int3(i, 0, 0)), b = Strips.Load(int3(i, 1, 0));
            float2 e = a.zw - a.xy, r = p - a.xy;
            if (length(r - e * saturate(dot(r, e) / max(dot(e, e), 1e-6))) > b.x + within) continue;
            if (near == 4) { way[0] = way[1]; done[0] = done[1]; way[1] = way[2]; done[1] = done[2]; way[2] = way[3]; done[2] = done[3]; near = 3; }
            way[near] = a; done[near] = b.xy; ++near;
        }
    }

    // Which field, and how far to its edge. Distances run straight between the pixels of the map.
    void Find(Texture2D Map, Texture2D Data, float4 Place, float2 p)
    {
        id = 0; high = 0; rut = 0; flat = 0; heap = 0; lean = 0; edge = -4; at = p; along = float2(1, 0);
        float2 c = (p - Place.xy) / Place.z * Place.w - 0.5;
        if (any(c < 1) || any(c > Place.w - 3)) return;
        int2 i = int2(floor(c));
        float2 f = c - i;
        // To whom a place belongs: to him whose edge is farthest behind it, seen from the four pixels around. Every pixel tells of its own field only,
        // for all others it lies as far outside as its own edge and the verge beside it; so the borders run straight and not along the pixels.
        float d[4], own[4], part[4], verge[4];
        for (int k = 0; k < 4; ++k)
        {
            int2 o = int2(k & 1, k >> 1);
            float4 m = Map.Load(int3(i + o, 0));
            part[k] = (o.x ? f.x : 1 - f.x) * (o.y ? f.y : 1 - f.y);
            d[k] = Two(m.gb) * 200 - 4;
            own[k] = Number(m);
            verge[k] = floor(round((1 - m.a) * 255) / 4) * 0.1;
        }
        edge = -1e6;
        for (int j = 0; j < 4; ++j)
        {
            float sum = 0;
            for (int k = 0; k < 4; ++k) sum += part[k] * (own[k] == own[j] ? d[k] : -d[k] - (own[k] > 0.5 && own[j] > 0.5 ? verge[k] : 0));
            if (sum > edge) edge = sum, id = own[j];
        }
        for (int n = 0; n < 4; ++n) if (own[n] != id) d[n] = -d[n] - verge[n];
        if (id < 0.5 || edge < -0.25 - 0.8 * Wave(p / 1.9) - 0.5 * Wave(p / 0.5)) { id = 0; edge = -4; return; }      // grass of the verge
        float2 inward = float2(d[1] + d[3] - d[0] - d[2], d[2] + d[3] - d[0] - d[1]);
        inward /= max(length(inward), 1e-4);
        made = 0;
        for (int s = 0; s < near; ++s)
        {
            float2 e = way[s].zw - way[s].xy, r = p - way[s].xy;
            float long_ = max(length(e), 1e-3), on = dot(r, e) / long_, off = (e.x * r.y - e.y * r.x) / long_, rag = 0.12 * Wave(p / 0.7) + 0.10 * Wave(p / 0.21);
            if (on > -0.3 + rag && on < long_ + rag && abs(off) + rag < done[s].x) made = done[s].y, lane = off;
        }
        if (id + 1024 * made != last)
        {
            // Eight rows for each half of a month.
            last = id + 1024 * made;
            int x = int(id), y = 8 * int(Now);
            if (made > 0.5)
            {
                // What the farmer's year brings next of this kind is here already.
                float before = Data.Load(int3(x, y + 2, 0)).r;
                bool same = round(Data.Load(int3(x, y + 1, 0)).a * 255) == made;
                for (int s = 1; s < 12; ++s)
                {
                    int z = 8 * ((int(Now) + s) % 24);
                    if (round(Data.Load(int3(x, z + 1, 0)).a * 255) == made && !(same && Data.Load(int3(x, z + 2, 0)).r == before)) { y = z; break; }
                }
            }
            float4 a = Data.Load(int3(x, y, 0)), b = Data.Load(int3(x, y + 1, 0)), e = Data.Load(int3(x, y + 2, 0)), t = Data.Load(int3(x, y + 3, 0)), g = Data.Load(int3(x, y + 4, 0)),
                   h = Data.Load(int3(x, y + 5, 0)), j = Data.Load(int3(x, y + 6, 0)), l = Data.Load(int3(x, y + 7, 0));
            middle = float2(Two(a.rg), -Two(a.ba)) * 16384 + float2(-8192, 8192);
            turn = Two(b.rg) * 6.2831853;
            tall = b.b * 5.1; state = round(b.a * 255); layer = round(e.r * 255); lines = e.g * 51; gauge = e.b * 5.1; wheel = e.a * 1.275;
            tint = t.rgb * 2.55; lodged = t.a; soil = g.rgb * 2.55; uneven = g.a; worn = h.r; weeds = h.g; row = 4 / max(round(h.b * 255), 0.01); gap = h.a;
            size = max(j.r * 127.5, 0.5); soft = j.g * 51; wind = j.b; detail = round(j.a * 255); pool = l.r; float kinds = floor(round(l.g * 255) / 32); drawn = fmod(round(l.g * 255), 32) > 8 ? 1 : 0; swath = fmod(kinds, 2); round_field = kinds > 3.5 ? 2 : kinds > 1.5 ? 1 : 0; proud = l.b; turf = l.a;
        }
        // The rows. Along the edge the last round of the drill follows the edge.
        along = float2(cos(turn), -sin(turn));
        float2 q = p - middle;
        at = float2(dot(q, along), dot(q, float2(-along.y, along.x)));
        float half_ = max(lines, 12) / 2;
        // 1: watered by an arm that turns about its middle; 2: rows that follow a hill. Both run in circles, and `turn` tells where from the middle the field lies.
        if (round_field > 0.5) { float far_ = max(length(q), 0.5); float2 way_ = along; along = float2(-q.y, q.x) / far_; at = float2(atan2(way_.x * q.y - way_.y * q.x, dot(way_, q)) * far_, far_); }
        if (round_field != 1 && state < 3.5 && edge < half_ && length(inward) > 0.5) { along = float2(-inward.y, inward.x); at = float2(dot(q, along), edge); }
        Stand(q, turn, half_);
    }

    void Stand(float2 q, float turn, float half_)
    {
        float2 way = float2(cos(turn), -sin(turn));
        float v = round_field > 0.5 ? length(q) : dot(q, float2(-way.y, way.x));
        float ragged = 0.10 * Wave(q * 3.1) + 0.06 * Wave(q * 11);
        float stand = smoothstep(0.15, 0.5, edge + 2 * ragged);
        if (state > 3.5)
        {
            // Nothing was sown here: it thins out at its edge.
            // The map holds its torn edge; here only what is smaller than its pixels.
            float worn_ = min(0.5 * soft, 7);
            stand = smoothstep(-0.5, 0.7, edge + 1.6 * Wave(q / 1.1) + 0.8 * Wave(q / 0.33) - worn_ * (0.4 - Wave(q / 2.9) - 0.8 * Wave(q / 0.9)));
            // A track: two lanes that wheels keep bare, and grass between them.
            if (lines > 0.5) stand *= 1 - smoothstep(0.22, 0.50, abs(edge - lines + 0.85) + 0.35 * Wave(q / 2.3) + 0.3 * Wave(q / 0.4));
            heap = 0; flat = 0; rut = 0;
            high = stand * (1 + 0.3 * uneven * (Wave(q / 9) + Wave(q / 2.3)));
            return;
        }
        if (lines > 0.5)
        {
            // The sprayer: once around, then up and down; two lines are joined by a turn at the end.
            float wobble = 0.16 * Wave(q / 14 + 7) + 0.06 * Wave(q / 3.7);
            float pair = v - 2 * lines * floor(v / (2 * lines) + 0.5), round_ = min(half_ - 1.5, 10.0), deep = edge - half_;
            float2 k = float2(abs(pair) - half_ + round_, round_ - deep);
            float loop_ = length(max(k, 0)) + min(max(k.x, k.y), 0) - round_;
            float around = abs(deep), line_ = deep > -0.5 ? min(around, abs(loop_)) : around;
            if (round_field == 1) line_ = abs(length(q) - lines * max(floor(length(q) / lines + 0.5), 1)) + gauge / 2;       // one track for each tower of the arm
            // Plants lean into the marks and hide them here and there.
            float torn_ = 0.16 * Wave(q / 0.9) + 0.20 * Wave(q / 0.31) + 0.14 * Wave(q / 0.13), over = 0.10 * Wave(q / 5.3) + 0.08 * Wave(q / 1.7);
            rut = 1 - smoothstep(wheel / 2 - 0.09, wheel / 2 + 0.10, abs(line_ + wobble * 0.5 - gauge / 2) + torn_ * 0.8 + over);
            if (round_field == 1 && length(q) < 2.5) rut = 1;
        }
        if (state < 0.5)
        {
            high = stand * (1 - rut) * (1 + 0.10 * uneven * (Wave(q / 9) + Wave(q / 2.3)));
            // Plants in wide rows leave a lane between them; here and there one is missing.
            if (gap > 0.01)
            {
                // Each plant is a bush of its own: the row is a chain, not a hedge that was cut.
                float2 bush = float2(at.x / (0.45 * row), floor(at.y / row) * 7.3);
                high *= (1 - smoothstep(0.30, 0.66, abs(frac(at.y / row) - 0.5) / max(1 - gap, 0.05) + 0.40 * Wave(at / (0.4 * row)) + 0.25 * Wave(at / (0.13 * row)))) * (0.80 + 0.70 * Wave(bush) + 0.35 * Wave(at / (0.11 * row)));
            }
            if (lodged > 0)
            {
                // The share of the ground above the limit is the share that lies. Bundles fall together: the rim is torn along the fall.
                float2 fall = normalize(float2(Wave(q / 31 + 2), Wave(q / 31 + 8)) + 0.001);
                float2 torn = float2(dot(q, fall) / 2.6, dot(q, float2(-fall.y, fall.x)));
                float bias = Wave(q / 17) + 0.7 * Wave(q / 6 + 3) + 0.35 * Wave(q / 2.2) + 0.15 * Wave(torn / 0.6) + 0.12 * Wave(torn / 0.22);
                float limit = 0.72 - 1.15 * sqrt(saturate(lodged)) - 0.5 * pow(saturate(lodged), 4);
                flat = smoothstep(limit - 0.03, limit + 0.09, bias + 0.10 * rut);
                high *= lerp(1, 0.38 + 0.30 * Wave(q / 1.3) + 0.25 * Wave(torn / 0.3), flat);
            }
        }
        else if (state < 1.5 && swath < 0.5) high = 0;      // the straw is baled and gone
        else if (state < 1.5)
        {
            // The combine lays the straw of 6 m in one swath: around the field first, then up and down.
            float cut = 6.0, w = edge < 2 * cut ? edge : v + 0.35 * Wave(q / 9);
            float beside = made > 0.5 ? lane : w - cut * (floor(w / cut) + 0.5);
            float off = abs(beside + 0.30 * Wave(q / 2.3)) + 0.30 * Wave(q / 0.9) + 0.22 * Wave(q / 0.28) + 0.14 * Wave(q / 0.1);
            heap = stand * saturate(1 - off * off / (0.62 * 0.62));     // a round heap, thin at its rim
            high = heap * (0.75 + 0.6 * Wave(q / 0.8) + 0.5 * Wave(q / 0.22) + 0.3 * Wave(q / 0.08));
            // The combine's own wheels press the stubble down on both sides of it.
            rut = stand * (1 - smoothstep(0.22, 0.38, abs(abs(beside) - 1.36) + 0.2 * Wave(q / 0.7)));
        }
        else if (state > 2.5)
        {
            float ridge = 0.75, w = edge < half_ ? edge : v;
            high = stand * (0.5 + 0.5 * cos(6.2831853 * w / ridge));
        }
        else high = 0;
    }
} F;
"""

FIELD_SEEN = """
if (FieldPlace.z > 0)
{
    float2 g = q.xy, gx = qx.xy, gy = qy.xy;
    float pixel = max(length(gx), length(gy));
    F.last = -1; F.state = 0; F.tall = 0; F.Now = clamp(floor(2 * (Now.w - 1)), 0, 23);
    float3 eye = normalize(E), sun = normalize(Sun);
    F.Near(Strips, int(StripCount.x), g, 6 + pixel);
    F.Find(FieldMap, FieldData, FieldPlace, g);
    float top = F.id > 0.5 ? max(F.tall, 0.02) : 0, down = 0;     // down: how deep below the top of the crop, 0 to 1
    // Plants stand up from the ground: go from above down the line of sight until one is met.
    // The ground below it may rise: what counts is how fast the line of sight leaves the slope, or grass at the foot of a wall would stand before the wall.
    float2 falls_ = up.xy / max(up.z, 0.05);
    float lifts = eye.z + dot(falls_, eye.xy);
    bool close_ = pixel < 0.35 && eye.z > 0.04 && lifts > 0.04;
    float near_ = 1 - smoothstep(0.12, 0.34, pixel);      // from far a crop is one even top: the way there is a long one, or a line would show
    if (close_)
    {
        float reach = 1.3;      // no field that is looked into stands higher, but for maize
        if (F.id > 0.5) reach = max(F.tall * 1.15, 0.1);
        float2 slant = eye.xy / max(lifts, 0.12);
        int steps = int(clamp(reach * length(slant) / max(pixel, 0.03), 4, 22));
        float last = reach, met = 0;
        for (int i = 1; i <= steps; ++i)
        {
            float z = reach * (1 - float(i) / steps);
            F.Find(FieldMap, FieldData, FieldPlace, g + slant * z);
            if (lerp(F.high > 0.1, F.high, near_) * F.tall > z) { met = z; break; }
            last = z;
        }
        if (met > 0)
        {
            for (int j = 0; j < 4; ++j)
            {
                float z = 0.5 * (met + last);
                F.Find(FieldMap, FieldData, FieldPlace, g + slant * z);
                if (lerp(F.high > 0.1, F.high, near_) * F.tall > z) met = z; else last = z;
            }
            F.Find(FieldMap, FieldData, FieldPlace, g + slant * met);
            top = F.high * F.tall;
            down = saturate(1 - met / max(F.tall, 0.01)) * (1 - F.flat) * (F.state < 0.5 || F.state > 3.5) * smoothstep(0.1, 0.4, F.tall) * near_;
        }
        else F.Find(FieldMap, FieldData, FieldPlace, g);
        g += slant * met;
        top = met;
    }
    if (F.id > 0.5)
    {
        float2 across_ = float2(-F.along.y, F.along.x);
        bool wild = F.state > 3.5;
        float2 uv = F.at / F.size, ux = float2(dot(gx, F.along), dot(gx, across_)) / F.size, uy = float2(dot(gy, F.along), dot(gy, across_)) / F.size;
        // Two places of the same picture, changed over slowly: no pattern repeats. Moved by whole rows.
        float turnover = (F.Wave(g / (1.33 * F.size)) + 0.5) * 7, pick = floor(turnover), part = turnover - pick;
        float lanes = max(round(4 / F.row), 1);
        float2 o0 = float2(F.Hash(float2(pick, 3)), floor(F.Hash(float2(pick, 9)) * lanes) / lanes), o1 = float2(F.Hash(float2(pick + 1, 3)), floor(F.Hash(float2(pick + 1, 9)) * lanes) / lanes);
        float sheet = F.layer;
        // The clay plates swell and close as soon as rain has soaked them.
        if (F.state > 1.5 && F.state < 2.5 && F.turf > 0.9 && F.Wave(g / 3.1) + 0.5 * F.Wave(g / 0.8) + 0.5 < 3 * Now.x) sheet = 0;
        bool ground_ = F.high < 0.35 && F.state < 0.5 && F.flat < 0.5 && (F.gap < 0.01 || F.rut > 0.5 || F.edge < 0.3);
        // Flowers stand in drifts; between them grows what the field has for a second picture.
        if (F.detail > 0.5 && F.size < 4.5 && F.Wave(g / 17 + F.id) + 0.7 * F.Wave(g / 6.1) + 0.45 * F.Wave(g / 1.9) + 0.3 * F.Wave(g / 0.5) + 0.2 * F.Wave(g / 0.17) < -0.06) sheet = F.detail;
        if (F.state < 1.5 && F.heap > 0.12) sheet = 1;   // 0 is bare soil, 1 loose straw
        else if (ground_) sheet = 0;
        float4 c0 = CropColour.SampleGrad(CropColourSampler, float3(uv + o0, sheet), ux, uy), c1 = CropColour.SampleGrad(CropColourSampler, float3(uv + o1, sheet), ux, uy);
        float4 s0 = CropShape.SampleGrad(CropColourSampler, float3(uv + o0, sheet), ux, uy), s1 = CropShape.SampleGrad(CropColourSampler, float3(uv + o1, sheet), ux, uy);
        float mix_ = smoothstep(0.35, 0.65, part + 0.3 * (c1.a - c0.a));
        float4 c = lerp(c0, c1, mix_), s = lerp(s0, s1, mix_);
        // Sun on the upper leaves and dusk between them: a canopy has far more contrast than its leaves have.
        float4 mean_ = CropColour.SampleLevel(CropColourSampler, float3(0.5, 0.5, sheet), 20);
        float upper = clamp((c.a - mean_.a) / max(mean_.a, 0.05), -1, 1), lum = dot(c.rgb, float3(0.3, 0.6, 0.1)) / max(dot(mean_.rgb, float3(0.3, 0.6, 0.1)), 0.001);
        float3 seen = c.rgb * clamp(pow(max(lum, 0.05), 0.8), 0.3, 2.2) * (1 + 0.45 * upper) * lerp(float3(0.90, 0.98, 1.20), float3(1.10, 1.02, 0.80), 0.5 + 0.5 * upper);
        float fine_ = saturate(0.10 / max(pixel, 0.001));     // what is small fades before it flickers
        // A photograph of a wide piece is blurred from near: a finer picture gives it grain.
        if (F.detail > 0.5 && F.size > 4.5 && fine_ > 0.01)
        {
            float2 v_ = F.at / 4, vx = ux * F.size / 4, vy = uy * F.size / 4;
            float4 d_ = CropColour.SampleGrad(CropColourSampler, float3(v_, F.detail), vx, vy), dm = CropColour.SampleLevel(CropColourSampler, float3(0.5, 0.5, F.detail), 20);
            float grain = dot(d_.rgb, float3(0.3, 0.6, 0.1)) / max(dot(dm.rgb, float3(0.3, 0.6, 0.1)), 0.001);
            seen *= lerp(1, clamp(grain, 0.35, 1.8), 0.7 * saturate(0.03 / max(pixel, 0.001)));
        }
        // Untouched land: what it looks like from the air is drawn in the photo; the surface gives it grain. Blades and stones keep some colour of their own.
if (F.drawn > 0.5)
        {
            // What is of another hue than the whole, stones in grass and grass between stones, keeps its own; the rest takes that of the photo.
            // Where its pieces would be seen to repeat the photo alone is left.
            float3 grey_ = float3(0.3, 0.6, 0.1);
            float mine_ = max(dot(seen, grey_), 0.001), all_ = max(dot(mean_.rgb, grey_), 0.001), drawn_ = dot(photo, grey_);
            float other = saturate(3.5 * length(seen / mine_ - mean_.rgb / all_) - 0.35);
            float high_ = max(seen.r, max(seen.g, seen.b));
            other = max(other, (1 - smoothstep(0.17, 0.32, 1 - min(seen.r, min(seen.g, seen.b)) / max(high_, 0.001))) * smoothstep(0.95, 1.1, photo.g / max(photo.r, 0.001)));      // stones stay grey in the greenest grass
            float3 blend_ = lerp(photo, seen / mine_ * drawn_, other) * pow(mine_ / (0.94 * all_), 0.8);
            seen = lerp(blend_, photo, 0.85 * smoothstep(0.06, 0.40, pixel));
        }
        // Wheels: between them and at their rims some plants live on.
        if (sheet < 0.5) seen *= F.soil * lerp(1, float3(0.62, 0.60, 0.58), F.rut * (1 - F.worn) + 0.2);
        else seen *= F.tint;
        float cover = 1;
        if (pixel > 0.1 && F.state < 0.5) // wheel marks finer than a pixel
        {
            cover = 1 - F.rut * saturate(F.wheel / pixel) * smoothstep(0.1, 0.4, pixel);
        }
        // Not two spots of a field have the same water, soil and food.
        float2 h = F.at;
        float wide = F.Wave(g / 61 + F.id * 17) + 0.7 * F.Wave(g / 23 + 5) + 0.45 * F.Wave(g / 7.7) + 0.45 * F.Wave(h / float2(19, 1.9) + 11) + 0.40 * F.Wave(h / float2(27, 0.45) + 3) * saturate(0.25 / max(pixel, 0.001));
        float strip = h.y / 3 + 0.05 * F.Wave(g / 2.1), side_ = frac(strip);
        float pass_ = lerp(F.Hash(float2(floor(strip), F.id)), F.Hash(float2(floor(strip) + 1, F.id)), smoothstep(0.86, 1, side_)) - 0.5, seam = 1 - smoothstep(0.05, 0.14 + pixel, abs(h.y - 3 * floor(h.y / 3 + 0.5)));
        if (wild) pass_ = 0, seam = 0;
        float poor = saturate(0.5 + F.uneven * (1.5 * wide + 0.8 * pass_) + 0.8 * seam * F.uneven) - 0.5;
        float alive = saturate((seen.g - seen.r) / max(seen.g, 0.001) * 3.5);     // what is dead does not turn yellow
        // In a dry year crops turn pale, first where the soil is thin; grass goes with the months and the warmth of the place.
        float plant = F.state == 2 || sheet < 0.5 ? 0 : alive;
        if (F.drawn > 0.5) seen = Yearly.Of(seen, Grass, 1.6 * wide, Yearly.Green(seen));
        else if (F.turf > 0.01 && F.turf < 0.9) seen = Yearly.Of(seen, Grass, 1.6 * wide, plant);
        else seen = lerp(seen, dot(seen, float3(0.3, 0.6, 0.1)) * float3(1.35, 1.12, 0.55), plant * Grass.y * Grass.y * 0.6 * saturate(0.15 + 1.2 * poor));       // least where somebody waters
        if (F.state > 0.5 && F.state < 1.5 && sheet > 1.5) seen = lerp(seen, float3(0.52, 0.41, 0.255) * (0.55 + 0.9 * c.a), saturate(0.55 + 0.9 * F.Wave(h / float2(9, 0.8)) + 0.8 * F.Wave(g / 2.7) + 0.8 * F.Wave(g / 0.4) * fine_));      // chaff
        if (sheet > 0.5) seen *= lerp(float3(1, 1, 1), poor > 0 ? lerp(float3(1.15, 1.15, 1.16), float3(1.42, 1.16, 1.05), alive) : lerp(float3(0.84, 0.82, 0.80), float3(0.70, 0.84, 0.86), alive), abs(poor) * 1.1);
        else
        {
            // Each pass of the machine turned other soil up, and wavers a little; where the land rises the soil is pale, in old channels dark.
            float way_ = h.y / 5.5 + 0.10 * F.Wave(g / 19) + 0.05 * F.Wave(g / 5), one_ = floor(way_), side2 = way_ - one_;
            float turned_ = lerp(F.Hash(float2(one_, F.id + 3)), F.Hash(float2(one_ + 1, F.id + 3)), smoothstep(0.80, 1, side2)) - 0.5;
            float mark_ = (1 - smoothstep(0.02, 0.05 + pixel / 5.5, abs(side2 - 0.9))) * saturate(0.5 / max(pixel, 0.01));
            float old = F.Wave(g / 83 + 9) + 0.6 * F.Wave(float2(dot(g, float2(0.8, 0.6)) / 90, dot(g, float2(-0.6, 0.8)) / 24) + F.id) + 0.35 * F.Wave(g / 11) + 0.2 * F.Wave(g / 3.7);
            float worked = F.state > 1.5 && F.state < 2.5 && F.turf < 0.9 ? 1 : 0.3;
            seen *= 1 + F.uneven * (0.35 * wide + worked * (0.30 * turned_ + 0.55 * old)) - 0.18 * worked * mark_;
            seen = lerp(seen, dot(seen, float3(0.3, 0.6, 0.1)) * float3(1.22, 1.0, 0.72), worked * saturate(0.9 * old));      // pale and chalky
        }
        if (F.state > 0.5 && F.state < 1.5)
        {
            // Dust and chaff in the wheel marks; weeds and lost grain come up in stripes, least under the swath.
            seen *= 1 - 0.22 * F.rut * (1 - saturate(F.heap * 4));
            float weed = F.Wave(g / 13 + 4) + 0.7 * F.Wave(g / 4.1) + 0.5 * F.Wave(h / float2(6, 0.6)) + 0.5 * F.Wave(g / 0.45) + 0.4 * F.Wave(g / 0.14) * fine_;
            weed = smoothstep(0, 0.35, weed + 0.75 - 1.5 * (1 - F.weeds)) * (F.weeds > 0.01) * (1 - saturate(F.heap * 3)) * (1 - 0.6 * F.rut);
            seen = lerp(seen, lerp(float3(0.06, 0.13, 0.03), float3(0.16, 0.21, 0.05), saturate(0.5 + F.Wave(g / 3.3) + 1.1 * F.Wave(g / 0.17) * fine_)) * (0.5 + 1.0 * c.a), 0.85 * weed);
            if (sheet == 1) seen *= 1 + fine_ * (0.55 * F.Wave(g / 0.30) + 0.45 * F.Wave(g / 0.11));
        }
        float3 n = float3(s.rg * 2 - 1, 0);
        // Lying plants all point one way and shine; the way turns slowly.
        if (F.flat > 0.02)
        {
            float a = 6.28 * F.Wave(g / 6.5) + 3 * F.Wave(g / 1.7);
            float streak = F.Wave(float2(dot(g, float2(cos(a), sin(a))) * 2.5, dot(g, float2(-sin(a), cos(a))) * 22));
            seen = lerp(seen, seen * lerp(float3(1.06, 1.06, 1.10), float3(1.22, 1.20, 1.55), alive) * (1 + 0.9 * streak * saturate(0.06 / max(pixel, 0.004))), F.flat);
            n.xy = lerp(n.xy, 0.55 * float2(cos(a), sin(a)), F.flat * 0.7);
        }
        // Gusts run through standing plants as waves: they bow, and one sees the pale side of the leaves, then the dark gaps behind the wave.
        if (F.wind > 0.01 && Air.w > 0.5 && F.state != 2)
        {
            float2 b_ = (g - Air.yz) * 6.2831853 / 1600, wob = 0.9 * float2(F.Wave(g / 11), F.Wave(g / 9 + 4));
            float2 way = Air.w > 0.5 ? normalize(Wind.xy + 1e-3) : float2(1, 0);
            float w1 = sin(dot(b_, float2(137, 61)) + 4 * wob.x) + sin(dot(b_, float2(-71, 149)) + 5 * wob.y) + 0.8 * sin(dot(b_, float2(203, -97)) + 1 + 4 * wob.x) + 0.7 * sin(dot(b_, float2(89, 251)) + 2);
            float w2 = sin(dot(b_, float2(43, 29))) + sin(dot(b_, float2(-37, 59)) + 1);      // the gusts themselves
            float bow = F.wind * smoothstep(1.5, 13, Air.w) * (0.55 + 0.45 * saturate(0.5 + 0.4 * w2)) * w1 / 3.5 * F.high;
            bow *= saturate(1.5 / max(pixel, 0.01) - 0.3);
            seen *= 1 + clamp(0.34 * bow, -0.35, 0.45);
            n.xy += 0.5 * bow * float2(dot(way, F.along), dot(way, across_));
        }
        float fades = saturate(0.012 / max(pixel, 0.001));
        float2 bend2 = (F.along * n.x - across_ * -n.y) * lerp(0.35, 1.0, fades);
        // Shade: of the leaves on each other (in the picture), of the crop on the wheel marks, and deep in a wall of stems.
        float shade = lerp(lerp(0.40, 0.10, alive), lerp(1.05, 0.92, alive), s.b);     // dry straw lets light through and throws it on
        shade *= lerp(1, 0.22, saturate(down * 1.2));
        float lit = 1;
        if (pixel < 0.6 && sun.z > 0.03 && F.state != 2 && F.tall > 0.12)
        {
            float2 away = sun.xy / max(sun.z + dot(falls_, sun.xy), 0.12);
            float full = F.tall, base = max(top, 0), hidden = 0;
            float own = F.high * F.tall;
            Crops S = F;
            for (int i = 1; i <= 7; ++i)
            {
                float z = base + (full * 1.05 - base) * i / 7.0;
                S.Find(FieldMap, FieldData, FieldPlace, g + away * (z - base));
                hidden = max(hidden, saturate((S.high * S.tall - z - 0.06 * full) / (0.10 * full + 0.02)));
            }
            lit = 1 - 0.72 * hidden * smoothstep(0.03, 0.12, full) * (1 - smoothstep(0.25, 0.6, pixel));
        }
        // Looking down the sun's way one sees no shadows: the crop is brighter there, and darker against the light.
        float hot = dot(eye, sun);
        float roughCrop = F.state < 0.5 ? 1 : 0.6;
        float look = 1 + roughCrop * (0.30 * exp((hot - 1) * 14) + 0.16 * (hot - 0.55));
        if (pixel < 0.25 && F.heap + F.flat > 0.02)
        {
            // The slope of a heap and of lying bundles
            float step_ = max(0.05, pixel), mine = F.high * F.tall;
            Crops S = F;
            S.Find(FieldMap, FieldData, FieldPlace, g + float2(step_, 0)); float dx = S.high * S.tall - mine;
            S.Find(FieldMap, FieldData, FieldPlace, g + float2(0, step_)); float dy = S.high * S.tall - mine;
            bend2 -= clamp(float2(dx, dy) / step_, -1.2, 1.2) * 0.6 * saturate(F.heap * 4 + F.flat);
        }
        float3 there = seen * shade * lit * look * lerp(0.86, 0.66, alive);
        if (F.state < 0.5 && F.gap > 0.01) there *= lerp(0.72, 1, near_);      // the dark between the rows, too fine to be seen
        there = max(lerp(dot(there, float3(0.3, 0.6, 0.1)), there, 1 - 0.10 * alive), 0);
        if (cover < 1) there = lerp(CropColour.SampleLevel(CropColourSampler, float3(0.5, 0.5, 0), 20).rgb * F.soil * 0.55, there, cover);
        there *= lerp(1, 1.75, Now.x * alive);      // rain darkens soil and straw far more than leaves
        float whole = wild && F.drawn < 0.5 ? saturate(F.high * 1.6) : 1;
        color = lerp(color, there, whole);
        bend = lerp(bend, float3(bend2, 0), whole);
        // Water stands in wheel marks, between ridges, and in the hollows of bare soil.
        float hollow = F.state > 2.5 && F.state < 3.5 ? 1 - F.high : F.state < 0.5 && !ground_ ? 0 : F.state == 2 ? saturate(0.65 - 0.9 * upper) : 1.3;
        Pool = saturate(max(F.pool * hollow, F.state < 0.5 ? F.rut * F.worn * 1.3 : 0)) * saturate(0.4 / max(pixel, 0.001)) * whole;
        // Thin snow lies in the furrows first; ridges, clods, stubble and stalks look out of it.
        Holds = 1 - F.proud * whole * saturate(F.state > 2.5 && F.state < 3.5 ? F.high : lerp(0.5, 0.5 + 0.9 * upper, fine_) + 0.4 * wide);
        bend = float3(bend2, 0);
    }
}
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
    inputs["Relief"] = (node(m, "TextureObjectParameter", -1500, 2100, parameter_name="Relief", texture=white, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "")
    inputs["ReliefPlace"] = (node(m, "VectorParameter", -1100, 750, parameter_name="ReliefPlace", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
    crops = pictures()
    for i, name in enumerate(("FieldMap", "FieldData", "Strips")):
        inputs[name] = (node(m, "TextureObjectParameter", -1500, 1450 + 150 * i, parameter_name=name, texture=white, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "")
    for i, name in enumerate(("CropColour", "CropShape")):
        inputs[name] = (node(m, "TextureObjectParameter", -1500, 1750 + 150 * i, parameter_name=name, texture=crops, sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "")
    inputs["StripCount"] = (node(m, "VectorParameter", -1100, 850, parameter_name="StripCount", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
    inputs["FieldPlace"] = (node(m, "VectorParameter", -1100, 800, parameter_name="FieldPlace", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
    inputs["E"] = (node(m, "CameraVectorWS", -1100, 900), "")
    inputs["Sun"] = (node(m, "SkyAtmosphereLightDirection", -1100, 1000), "")
    inputs["Now"] = weather_inputs(m, -1100, 1200)["Now"]
    for i, name in enumerate(("Air", "Wind")):
        inputs[name] = (node(m, "CollectionParameter", -1100, 1400 + 100 * i, collection=WEATHER, parameter_name=name), "")
    inputs["Grass"] = (node(m, "CollectionParameter", -1100, 1300, collection=WEATHER, parameter_name="Grass"), "")
    seen = TERRAIN.replace("Normal = normalize(up + bend);", FIELD_SEEN + "Normal = normalize(up + bend);")
    code = custom(m, FIELD + seen, inputs, "FLOAT3", -450, 0)
    extra = unreal.CustomOutput()
    extra.set_editor_property("output_name", "Normal")
    extra.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    sky = unreal.CustomOutput()     # how much of it the trees leave to the floor
    sky.set_editor_property("output_name", "Sky")
    sky.set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT1)
    more = []       # where water stands after rain, and how well snow holds
    for name in ("Pool", "Holds"):
        more.append(unreal.CustomOutput())
        more[-1].set_editor_property("output_name", name)
        more[-1].set_editor_property("output_type", unreal.CustomMaterialOutputType.CMOT_FLOAT1)
    code.set_editor_property("additional_outputs", [extra, sky, *more])
    lib.connect_material_property(code, "Sky", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    m.set_editor_property("tangent_space_normal", False)
    dry = (node(m, "Constant", -450, 400, r=0.88), "")
    state = (wet(m, -450, 1700, (code, "Pool")), "")
    out = under_snow(m, "normalize(V) + float3(-slope, 0)", (custom(m, "return C * lerp(1, 0.45, S.x) * lerp(1, 0.45, S.y);", {"C": (code, "return"), "S": state}, "FLOAT3", 0, 0), ""),
                (custom(m, "return lerp(lerp(R, 0.72, S.x), 0.06, S.y);", {"R": dry, "S": state}, "FLOAT1", 0, 300), ""),
                (custom(m, "return normalize(lerp(C, normalize(V) + float3(S.zw, 0), 0.95 * S.y));", {"C": (code, "Normal"), "S": state, "V": inputs["V"]}, "FLOAT3", 0, 600), ""), (code, "Holds"), (code, "Sky"))
    kind = unreal.MaterialProperty
    for value, to in zip(out, (kind.MP_BASE_COLOR, kind.MP_ROUGHNESS, kind.MP_NORMAL)):
        lib.connect_material_property(value[0], "", to)
    # From afar stalks and grains hide each other's mirrors: a meadow before the sun, or in the shade below a blue sky, does not turn white.
    # In rain it becomes darker, not a mirror: drops sit on stalks and litter that lean every way, and a floor that mirrors the grey sky looks like ice.
    far = custom(m, "return lerp(0.07 * (1 - 0.6 * smoothstep(500, 15000, D)), 0.09 * (1 - 0.6 * smoothstep(500, 15000, D)), Now.x) * lerp(0.15, 1, Sky) + 0.45 * S.y;", {"D": inputs["D"], "Now": inputs["Now"], "Sky": (code, "Sky"), "S": state}, "FLOAT1", -450, 500)
    lib.connect_material_property(far, "", unreal.MaterialProperty.MP_SPECULAR)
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


# Low and middle clouds, see docs/clouds.md, scripts/assets/les.py for the air they come from, clouds.py for the files and RobosimWeather.cpp for the
# numbers. All in metres. A: base, thickness, 1 / period, cover. B: how far it has come (x, y), the way of the file's x axis (cos, sin).
# C: light taken per metre by 1 g/kg of water, how much the finer turbulence moves the edge, 1 / period of that, more water everywhere (in the code of the file).
# D: how much sooner it melts above and below than in the middle; how far it leans for each metre up, in the axes of the file.
CLOUDS = """
struct Sky
{
    // The water at a place, g/kg. The files hold what was computed, 25 to 100 m from point to point; noise gives what is smaller.
    float At(Texture2D Map, SamplerState MapSampler, Texture3D Vol, SamplerState VolSampler, Texture3D Shape, SamplerState ShapeSampler,
             Texture3D Edge, SamplerState EdgeSampler, float4 A, float4 B, float4 C, float4 D, float3 p, float seconds, bool rough)
    {
        float h = (p.z - A.x) / max(A.y, 1);
        if (A.w <= 0 || h <= 0 || h >= 1) return 0;
        float2 q = p.xy - B.xy;
        q = float2(dot(q, B.zw), dot(q, float2(-B.w, B.z))) - D.yz * max(p.z - A.x, 0);
        float v = Vol.SampleLevel(VolSampler, float3(q * A.z, clamp(h, 0.01, 0.99)), 0).r - 0.4 + C.w;
        // Clouds that this share of the sky has no room for melt away; MELT and SOFT of clouds.py. Sheets first above and below: their rims are thin.
        float rim = 2 * h - 0.9, late = Map.SampleLevel(MapSampler, q * A.z, 0).r - A.w + D.x * rim * rim * saturate(5 - 5 * A.w), melt = 0.8 * saturate(late / 0.2);
        v -= melt;
        if (rough) return v > -0.25 ? 1 : 0;
        if (v <= -0.25) return 0;
        float3 at = float3(q, p.z - seconds * 0.5) * C.z;
        float3 big = Shape.SampleLevel(ShapeSampler, at, 0).rgb, small = Edge.SampleLevel(EdgeSampler, at * 7.3 + big * 0.12, 0).rgb;
        // Air that rises starts to condense everywhere at the same height: undersides are flat and soft.
        // High up all is ice, which falls slowly out of every billow and leaves it smooth.
        float calm = lerp(0.2 - 0.17 * saturate(A.y / 5000 - 0.2), 1, saturate((p.z - A.x) / max(300, 0.1 * A.y))) * lerp(1, 0.4, saturate((p.z - 9000) / 3000));
        // The billows between two points of the file: turbulence carries the cloud along with it, up to about two of its cells.
        if (v < 0.6)
        {
            float3 off = ((big - 0.5) + (small - 0.5) * 0.35) * calm * C.y * 25 / (512 * A.z) * saturate((0.6 - v) / 0.35);
            v = Vol.SampleLevel(VolSampler, float3((q + off.xy) * A.z, clamp(h + off.z / A.y, 0.01, 0.99)), 0).r - 0.4 + C.w - melt;
        }
        // And bites shreds out of what is thin.
        float n = big.r * 0.45 + big.b * 0.3 + small.r * 0.25 - 0.5, near = saturate(1.15 - 1.6 * v);
        v += C.y * 2 * n * near * near * calm;
        // It thins out over some metres; sheets and dying shreds hold little water and are thin of themselves.
        v = max(v, 0) / 0.6;
        return 3 * v * v;
    }

    // Rain or snow on its way down from towers. RainA: base, 1 / period, light it takes per metre in the middle, the share beside. B: as above; C: how far drops stay behind.
    float Curtain(Texture2D RainMap, SamplerState RainMapSampler, Texture3D Shape, SamplerState ShapeSampler, float4 A, float4 B, float4 C, float3 p, float3 eye, float seconds)
    {
        if (A.z <= 0 || p.z > A.x + 300) return 0;
        // Near by the haze of the air and the drops themselves show it.
        float far = smoothstep(400, 2500, length(p - eye));
        if (far <= 0) return 0;
        float2 q = p.xy + C.xy * max(A.x - p.z, 0) - B.xy;
        q = float2(dot(q, B.zw), dot(q, float2(-B.w, B.z)));
        float hard = RainMap.SampleLevel(RainMapSampler, q * A.y, 0).r;
        if (hard <= 0.004) return 0;
        // It hangs in strands.
        float strand = Shape.SampleLevel(ShapeSampler, float3(q / 2900, (p.z + seconds * 7) / 21000), 0).r;
        hard *= saturate(1 + 2.4 * (strand - 0.5));
        return A.z * pow(hard, 0.67) * far * saturate((A.x + 300 - p.z) / 300);
    }

    // How much cloud lies over a place, as an optical depth: three looks upwards.
    float Over(Texture2D Map, SamplerState MapSampler, Texture3D Vol, SamplerState VolSampler, float4 A, float4 B, float4 C, float4 D, float3 p)
    {
        if (A.w <= 0 || p.z >= A.x + A.y) return 0;
        float2 q = p.xy - B.xy;
        q = float2(dot(q, B.zw), dot(q, float2(-B.w, B.z))) - D.yz * max(p.z - A.x, 0);
        float less = 0.4 - C.w + 0.8 * saturate((Map.SampleLevel(MapSampler, q * A.z, 0).r - A.w) / 0.2), sum = 0;
        const float2 Looks[3] = {float2(60, 130), float2(300, 420), float2(1100, 1500)}; // so many metres up, and for how many it stands
        for (int i = 0; i < 3; ++i)
        {
            float h = (p.z + Looks[i].x - A.x) / A.y;
            if (h <= 0 || h >= 1) continue;
            float v = max(Vol.SampleLevel(VolSampler, float3(q * A.z, h), 0).r - less, 0) / 0.6;
            sum += 3 * v * v * Looks[i].y;
        }
        return sum * C.x;
    }
} S;
"""


def cloud_noise():
    """The two volumes of noise, from the flat pictures of scripts/assets/clouds.py."""
    tools = unreal.AssetToolsHelpers.get_asset_tools()
    folder = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "../build/noise/"
    made = []
    for name, size in (("T_CloudShape", 128), ("T_CloudEdge", 32)):
        task = unreal.AssetImportTask()
        for key, value in dict(filename=folder + name + ".png", destination_path=FOLDER, destination_name=name + "_flat", automated=True, save=True, replace_existing=True).items():
            task.set_editor_property(key, value)
        tools.import_asset_tasks([task])
        flat = unreal.load_asset(f"{FOLDER}/{name}_flat")
        flat.set_editor_property("srgb", False)
        flat.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
        volume = tools.create_asset(name, FOLDER, unreal.VolumeTexture, unreal.VolumeTextureFactory())
        volume.set_editor_property("srgb", False)
        volume.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
        volume.set_editor_property("mip_gen_settings", unreal.TextureMipGenSettings.TMGS_NO_MIPMAPS)
        volume.set_editor_property("source2d_texture", flat)  # before the sizes, which it guesses
        volume.set_editor_property("source2d_tile_size_x", size)
        volume.set_editor_property("source2d_tile_size_y", size)
        assets.save_loaded_asset(flat)
        assets.save_loaded_asset(volume)
        made.append(volume)
    return made


def clouds():
    m = new_material("M_Clouds")
    m.set_editor_property("material_domain", unreal.MaterialDomain.MD_VOLUME)
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_ADDITIVE)
    m.set_editor_property("used_with_volumetric_cloud", True)
    shape, edge = cloud_noise()
    kind = unreal.MaterialSamplerType
    inputs = {"P": (node(m, "WorldPosition", -1400, 0), ""), "Up": (node(m, "CloudSampleAttribute", -1400, 100), "Altitude"),
              "Seconds": (node(m, "ScalarParameter", -1400, 200, parameter_name="Seconds", default_value=0), ""),
              "Shape": (node(m, "TextureObjectParameter", -1400, 300, parameter_name="Shape", texture=shape, sampler_type=kind.SAMPLERTYPE_LINEAR_COLOR), ""),
              "Edge": (node(m, "TextureObjectParameter", -1400, 500, parameter_name="Edge", texture=edge, sampler_type=kind.SAMPLERTYPE_LINEAR_COLOR), "")}
    fine, rough, over = "", "", ""
    for i in range(3):
        inputs[f"Map{i}"] = (node(m, "TextureObjectParameter", -1000, 300 * i, parameter_name=f"Map{i}", texture=unreal.load_asset(WHITE), sampler_type=kind.SAMPLERTYPE_COLOR), "")
        inputs[f"Vol{i}"] = (node(m, "TextureObjectParameter", -1000, 300 * i + 100, parameter_name=f"Vol{i}", texture=shape, sampler_type=kind.SAMPLERTYPE_LINEAR_COLOR), "")
        for j, name in enumerate("ABCD"):
            inputs[f"{name}{i}"] = (node(m, "VectorParameter", -1200, 1200 * i + 250 * j, parameter_name=f"{name}{i}", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
        call = f"S.At(Map{i}, Map{i}Sampler, Vol{i}, Vol{i}Sampler, Shape, ShapeSampler, Edge, EdgeSampler, A{i}, B{i}, C{i}, D{i}, p, Seconds, "
        fine += f"sum += {call}false) * C{i}.x;\n"
        rough += f"sum += {call}true) * C{i}.x;\n"
        over += f"sum += S.Over(Map{i}, Map{i}Sampler, Vol{i}, Vol{i}Sampler, A{i}, B{i}, C{i}, D{i}, p);\n"
    inputs["Eye"] = (node(m, "CameraPositionWS", -1400, 700), "")
    inputs["RainMap"] = (node(m, "TextureObjectParameter", -1000, 1000, parameter_name="RainMap", texture=unreal.load_asset(WHITE), sampler_type=kind.SAMPLERTYPE_COLOR), "")
    for j, name in enumerate("ABC"):
        inputs[f"Rain{name}"] = (node(m, "VectorParameter", -1200, 3800 + 250 * j, parameter_name=f"Rain{name}", default_value=unreal.LinearColor(0, 0, 0, 0)), "RGBA")
    curtain = "S.Curtain(RainMap, RainMapSampler, Shape, ShapeSampler, RainA, RainB, RainC, p, Eye / 100, Seconds)"
    fine += f"sum += {curtain};\n"
    rough += f"sum += {curtain} > 0 ? 1 : 0;\n"
    scalar = lambda name, value, y: (node(m, "ScalarParameter", -700, y, parameter_name=name, default_value=value), "")
    begin = CLOUDS + "float3 p = float3(P.xy / 100, Up / 100);\nfloat sum = 0;\n"
    # Thicker than Most a cloud looks the same, and the steps of the light through it get too long.
    thick = custom(m, begin + fine + "sum = Most * (1 - exp(-sum / Most)); return float3(sum, sum, sum);", {**inputs, "Most": scalar("Most", 0.06, 900)}, "FLOAT3", -500, 0)
    coarse = custom(m, begin + rough + "return float4(sum, 0, 0, 0);", inputs, "FLOAT4", -500, 400)
    white = node(m, "VectorParameter", -500, -200, parameter_name="White", default_value=unreal.LinearColor(1, 1, 1, 1))
    # Drops throw nearly all light on forwards, away from who looks: a curtain of rain is grey beside the white of the clouds.
    shaded = custom(m, "return W * (RainA.z > 0 ? lerp(Dim, 1, saturate((Up / 100 - RainA.x) / 300)) : 1);", {"W": (white, ""), "RainA": inputs["RainA"], "Up": inputs["Up"], "Dim": scalar("Dim", 0.42, 1700)}, "FLOAT3", -300, -200)
    lib.connect_material_property(shaded, "", unreal.MaterialProperty.MP_BASE_COLOR)
    lib.connect_material_property(thick, "", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
    # Light from the sky comes from above. Through a cloud that throws most light forward comes 1 / (1 + 0.11 depth) of it (two streams); x: how much at least.
    shade = node(m, "VectorParameter", -800, 200, parameter_name="Shade", default_value=unreal.LinearColor(0.06, 0.11, 0, 0))
    open_ = custom(m, begin + over + "return T.r + (1 - T.r) / (1 + T.g * sum);", {**inputs, "T": (shade, "RGBA")}, "FLOAT1", -500, 200)
    lib.connect_material_property(open_, "", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    out = node(m, "VolumetricAdvancedMaterialOutput", -200, 400, multi_scattering_approximation_octave_count=2, ground_contribution=True, ray_march_volume_shadow=True)
    lib.connect_material_expressions(coarse, "", out, "ConservativeDensity")
    for i, (pin, name, value) in enumerate((("PhaseG", "Forward", 0.8), ("PhaseG2", "Back", -0.25), ("PhaseBlend", "Blend", 0.4), ("MultiScatteringContribution", "Again", 0.55),
                                            ("MultiScatteringOcclusion", "Deep", 0.3), ("MultiScatteringEccentricity", "Even", 0.5))):
        assert lib.connect_material_expressions(scalar(name, value, 1000 + 100 * i)[0], "", out, pin), pin
    finish(m)


# Thin clouds of ice far up, drawn on the sky behind everything else. A and B as above, base above the ground of the Earth.
# C: optical depth of the thickest place, how strong the ring around the sun is, ranks at the edge.
ICE = """
float3 dir = -Parameters.CameraVector;
float3 sun = MaterialExpressionSkyAtmosphereLightDiskLuminance(Parameters, 0, -1) + MaterialExpressionSkyAtmosphereLightDiskLuminance(Parameters, 1, -1);
const float R = 6360e3;
float z = max(Eye.z / 100, 0), up = A.x - z;
if (A.w <= 0 || up <= 100 || dir.z < 0.004) return Air + sun;
float b = (R + z) * dir.z, far = up * (2 * R + A.x + z);
far = far / (b + sqrt(b * b + far));
float steep = max((b + far) / (R + A.x), 0.12);
float2 q = Eye.xy / 100 + dir.xy * far - B.xy;
float2 uv = float2(dot(q, B.zw), dot(q, float2(-B.w, B.z))) * A.z;
float pixel = far * 2 * abs(ResolvedView.ClipToView[0][0]) * ResolvedView.ViewSizeAndInvSize.z / sqrt(steep) * A.z * 1024;
float4 m = Map.SampleLevel(MapSampler, uv, max(log2(pixel), 0));
// Finer threads than the map holds, out of itself.
float2 fine = uv * float2(5, 7) + 0.37;
float detail = lerp(1, 0.55 + 0.9 * Map.SampleLevel(MapSampler, fine, max(log2(pixel * 7), 0)).g / 0.5 * 0.5, saturate(1.5 - log2(max(pixel * 7, 1)) / 4) * 0.7);
float depth = C.x * m.g * (0.75 + 0.5 * m.b) * detail * smoothstep(0, C.z, m.r - 1 + A.w + C.z * saturate((A.w - 0.9) * 10)) / steep;
float through = exp(-depth), some = 1 - through;
float3 place = float3(dir.xy * far, dir.z * far) * 100 + ResolvedView.TranslatedWorldCameraOrigin;
float3 light = MaterialExpressionSkyAtmosphereDistantLightScatteredLuminance(Parameters) * some;
for (uint i = 0; i < 2; ++i)
{
    float c = dot(dir, MaterialExpressionSkyAtmosphereLightDirection(Parameters, i)), angle = degrees(acos(clamp(c, -1, 1)));
    // Plates and columns throw most light forward, and with their prisms some of it 22 degrees aside, red innermost.
    float phase = 0.72 * (1 - 0.64) / pow(1.64 - 1.6 * c, 1.5) + 0.28;
    float3 ring = float3(21.7, 22.1, 22.6);
    ring = exp(-pow((angle - ring) / float3(0.45, 0.5, 0.6), 2)) * 0.9 + saturate((angle - 21.8) / 0.4) * exp(-(angle - 21.8) / 4.5) * 0.35;
    float3 E = MaterialExpressionSkyAtmosphereLightIlluminance(Parameters, place, i);
    // Seen through once, and then what was thrown about more than once.
    light += E / 12.566 * (phase + C.y * ring) * depth * exp(-0.6 * depth) + E * 0.06 * some * some;
}
float4 between = MaterialExpressionSkyAtmosphereAerialPerspective(Parameters, place);
float haze = exp(-far / 90000);
return (Air + sun * step(0, dir.z)) * through + Air * some * (1 - haze) + light * haze;
"""


def ice():
    m = new_material("M_Ice")
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("is_sky", True)
    zero = unreal.LinearColor(0, 0, 0, 0)
    inputs = {"Air": (node(m, "SkyAtmosphereViewLuminance", -900, 0), ""), "Eye": (node(m, "CameraPositionWS", -900, 100), ""),
              "Map": (node(m, "TextureObjectParameter", -900, 200, parameter_name="Map", texture=unreal.load_asset(WHITE), sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), "")}
    for j, name in enumerate("ABC"):
        inputs[name] = (node(m, "VectorParameter", -900, 400 + 200 * j, parameter_name=name, default_value=zero), "RGBA")
    lib.connect_material_property(custom(m, ICE, inputs, "FLOAT3", -400, 0), "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    finish(m)


# The surface of a sea, a lake or a river. A picture of a wind sea two octaves wide (scripts/assets/waves.py) is laid down in six sizes, from waves of a hand's breadth to
# those of a storm, each from the directions around the wind, and each runs as fast as waves of its length do. The wind only says how high each size is, after the slopes that Cox and
# Munk measured over the sea and the longest wave that it raises over `Fetch`. Waves smaller than a pixel count as roughness, so nothing flickers and the sun glitters as wide as it should.
WAVES = """
struct Waves
{
    float Chance(float i) { return frac(sin(i * 12.9898 + 4.1) * 43758.5453); }
    // Slope and height (metres) at m, and the variance of the slopes too small to be seen. dx, dy: a step of a pixel. Long: only waves longer than that.
    float4 Of(float2 m, float2 dx, float2 dy, float t, float2 wind, float fetch, float4 swell, float Long, Value N, Texture2D Tile, SamplerState Wrap)
    {
        float u = max(length(wind), 1.2);          // no open water is ever quite still
        float2 to = normalize(wind + float2(1e-3, 0));
        // The longest wave: of a grown sea, or what the fetch allows (JONSWAP).
        float peak = max(min(0.82 * u * u, 0.0812 * pow(fetch, 0.667) * pow(u, 0.667)), 0.05);
        float all = 0.003 * saturate(u / 2) + 0.00512 * u;          // the variance of all slopes, spread evenly over the octaves from a centimetre to the longest wave
        float octave = all / max(log2(peak / 0.01), 1);
        float2 slope = 0;
        float high = 0, lost = 0.0004 + octave * max(log2(0.1 / 0.01), 0);
        m += 2.6 * float2(N.At(m / 41), N.At(m / 41 + 50));          // the picture repeats; the sea does not
        for (int b = 0; b < 6; ++b)
        {
            float wave = 0.2 * pow(4.0, b), wide = wave * 32;
            float here = 2 * octave * exp(-1.25 * pow(wave / (1.4 * peak), 2)) * saturate(2.5 * peak / wave - 0.25);
            if (here < 1e-7 || wave * 1.6 < Long) continue;
            float whole = 0, some[8];
            for (int j = 0; j < 8; ++j)
            {
                float a = j * 0.785398 + b * 0.31;
                float aim = saturate((dot(to, float2(cos(a), sin(a))) - 0.38) / 0.62);
                some[j] = aim * aim;
                whole += some[j];
            }
            for (int i = 0; i < 8; ++i)
            {
                if (some[i] <= 0.001) continue;
                float a = i * 0.785398 + b * 0.31, id = b * 8 + i;
                float2 d = float2(cos(a), sin(a)), e = float2(-d.y, d.x);
                float run = sqrt(9.81 * wave / 6.2832) * (0.92 + 0.16 * Chance(id));
                float2 at = float2(dot(m, d) - run * t, dot(m, e)) / wide + float2(Chance(id + 50), Chance(id + 90));
                float part = here * some[i] / max(whole, 1e-3);
                float4 s = Long > 0 ? Tile.SampleLevel(Wrap, at, max(log2(Long / 3.5 / wide * 1024), 0))
                    : Tile.SampleGrad(Wrap, at, float2(dot(dx, d), dot(dx, e)) / wide, float2(dot(dy, d), dot(dy, e)) / wide);
                float2 g = (s.xy - 0.50196) * 8;
                slope += sqrt(part) * (g.x * d + g.y * e);
                lost += part * max(s.w * 10 - dot(g, g), 0);          // what the smaller copy of the picture has smoothed away
                high += sqrt(part) * (s.z - 0.50196) * 10 * 0.00571 * wide;
            }
        }
        if (swell.x > 0)
            for (int j = 0; j < 3; ++j)      // three close together: waves come in groups
            {
                float k = 6.2832 / (swell.y * (1 + 0.11 * (j - 1)));
                float a = (j - 1) * 0.16;
                float2 d = float2(swell.z * cos(a) - swell.w * sin(a), swell.z * sin(a) + swell.w * cos(a));
                float phase = k * (dot(d, m) + 3 * N.At(m / 70 + 31)) - sqrt(9.81 * k) * t + 2.1 * j;
                slope += d * swell.x * 0.25 * k * cos(phase);
                high += swell.x * 0.25 * sin(phase);
            }
        return float4(slope, high, lost);
    }
} Sum;
"""

# What comes ashore: crests that lie along the beach and break; each throws a sheet of water up the sand that slows down, stands, and runs back into the sea, faster and
# faster, until the next one meets it. Foam is carried by the sheet, up and down. d: metres to the shore, below 0 on land; out: the way to the sea.
SURF = """
struct Breakers
{
    float foam, high, moved;      // how thick the foam is; how high the water has run up, and how far, both in metres
    void Set(float2 m, float d, float2 out_, float t, float size, Value N)
    {
        float2 along = m - out_ * d;                                  // the next place on the line of the shore: all of one sheet belongs to it
        float uneven = N.At(along / 41) * 8 + N.At(along / 12) * 2.6;
        float period = 4 + 4 * size, apart = 6 + 12 * size;
        float turn = (max(d, 0) + uneven) / apart + t / period, age = frac((uneven) / apart + t / period), which = floor(uneven / apart + t / period);
        float strong = saturate(0.55 + 1.5 * (N.At(along / 27 + which * 7.3) + 0.25)), last = saturate(0.55 + 1.5 * (N.At(along / 27 + (which - 1) * 7.3) + 0.25));
        // Up in a third of the time, back in two: friction with the sand holds it longer on the way down.
        float rise = age < 0.34 ? 1 - (1 - age / 0.34) * (1 - age / 0.34) : 1 - pow((age - 0.34) / 0.66, 2);
        float reach = (0.55 + 0.45 * lerp(last, strong, smoothstep(0, 0.3, age))) * rise - 0.28;
        high = 0.42 * size * reach * saturate(1 - d / 20);
        float here = strong;
        moved = high / 0.075;                                         // a beach rises about 7 in 100
        d += moved;
        turn += (N.At((m + out_ * moved) / 3.7) * 0.7) / apart;
        float behind = 1 - frac(turn);                                // 1 at the front of a wave, 0 before the next one
        strong = saturate(0.55 + 1.5 * (N.At(along / 27 + floor(turn) * 7.3) + 0.25));
        float far = 5 + 45 * size, zone = saturate(1.35 * (1 - d / far));
        float front = smoothstep(0.90, 0.965, behind) * smoothstep(1.0, 0.985, behind);
        float sheet = smoothstep(0.1, 1.0, behind) * 1.05 * saturate(1.6 - 2.0 * d / far) + 0.35 * saturate(1.3 - 2.2 * d / far);
        // On the sand: it gets thick while it comes, then breaks up into a net that goes back with the water. It begins as the one before has ended, or the edge would jump.
        float comes = smoothstep(0, 0.16, age);
        float thrown = lerp(0.42, 1.0, comes * (1 - smoothstep(0.18, 0.75, age))) + 0.5 * smoothstep(0.9, 0.3, d) * smoothstep(0.5, 0.25, age) * comes;
        foam = lerp(max(front * 1.25, sheet) * strong, thrown * lerp(last, here, comes), smoothstep(3.5, 0.5, d)) * zone * saturate(4 * size);
    }
};
"""

WATER = NOISE + WAVES + SURF + """
float2 m = P.xy / 100, dx = ddx(m), dy = ddy(m);
float4 map = Shape.w > 0 ? Map.SampleGrad(Material.Clamp_WorldGroupSettings, At, ddx(At), ddy(At)) : float4(0.5, 0.5, 1, 1);
float2 flow = (map.xy - 0.5019608) * 8 * float2(1, -1);
float speed = length(flow), t = Air.x, white = saturate(1 - 2 * map.w), open = saturate(2 * map.w - 1);
float fetch = lerp(min(40, Shape.x), Shape.x, open * open);
float4 far = float4(Swell.x * open, Swell.yzw);
float2 wind = Sea.xy;
float d = map.z * 76 - 12, u = length(wind);
float4 s = Sum.Of(m, dx, dy, t, wind, fetch, far, 0, N, Tile, Material.Wrap_WorldGroupSettings);
float2 slope = s.xy;
float lost = s.w;
float foam = 0;
if (speed > 0.04)
{
    // What a stream carries: boils and ripples, drawn twice, each for a while, one fading in while the other fades out.
    float2 along = flow / speed, side = float2(-along.y, along.x);
    float rough = saturate(speed / 2.5) * (0.35 + 1.5 * white);
    for (int j = 0; j < 2; ++j)
    {
        float part = frac(t / 5 + 0.5 * j), share = 1 - abs(2 * part - 1);
        float2 q = m - flow * (part - 0.5) * 5 + 31.7 * j + 7.1 * floor(t / 5 + 0.5 * j);
        float2 r = float2(dot(q, along) * 0.45, dot(q, side));
        const float sizes[4] = {2.6, 0.9, 0.34, 0.13};
        for (int k = 0; k < 4; ++k)
        {
            float e = sizes[k] * 0.22;
            float here = N.Octave(r + 9 * k, sizes[k], w), ahead = N.Octave(r + 9 * k + float2(e, 0), sizes[k], w), beside = N.Octave(r + 9 * k + float2(0, e), sizes[k], w);
            slope += share * rough * 0.28 * (1 - 0.2 * k) * ((ahead - here) * along + (beside - here) * side) / 0.22;
            lost += share * rough * rough * 0.012 * (1 - saturate(sizes[k] / max(2 * w, 1e-5) - 0.5));
        }
        // Foam is drawn out along the stream with crisp cellular lace, gated strictly by rapid intensity.
        if (white > 0.01)
        {
            float2 way = along * 0.55;
            float torn = 0.45 * (N.Octave(q - way, 1.3, w) + N.Octave(q, 1.3, w) + N.Octave(q + way, 1.3, w)) + 0.4 * (N.Octave(q - 0.4 * way + 5, 0.45, w) + N.Octave(q + 0.4 * way + 5, 0.45, w));
            float2 curl = q + 0.25 * float2(N.At(q / 0.7), N.At(q / 0.7 + 7));
            float web = (1 - min(abs(N.At(curl / 0.28 + 11)) * 4.0, 1)) * 0.65 + (1 - min(abs(N.At(curl / 0.11 + 17)) * 4.0, 1)) * 0.35;
            foam += pow(share, 1.35) * 0.90 * smoothstep(0.02, 0.22, white) * smoothstep(0.32, 0.72, torn + 0.65 * web + 1.15 * white - 0.45);
        }
    }
}
// White horses: crests that break for some seconds, sharp in front, with lace behind (coverage after Monahan: 1% at 10 m/s, 10% at 20).
float cover = saturate(3.84e-6 * pow(u, 3.41)) * saturate(fetch / 5000);
if (cover > 1e-4)
{
    float2 to = wind / max(u, 0.1);
    float torn = N.Octave(m, 0.9, w) + 0.7 * N.Octave(m + 3, 0.31, w) + 0.5 * N.Octave(m + 8, 0.11, w);
    float2 curl = m + 0.5 * float2(N.At(m / 1.3), N.At(m / 1.3 + 7));
    float lace = lerp(0.5, 1 - min(abs(N.At(curl / 0.95) + 0.45 * N.At(curl / 0.38 + 3)) * 4.2, 1), saturate(0.33 / max(1.2 * w, 1e-4) - 0.3));
    float blown = N.At(m / 61) + 0.6 * N.At(m / 23 + 5);          // they come in groups
    for (int j = 0; j < 4; ++j)
    {
        float wide = clamp(0.036 * u * u, 0.9, 12) * (1.25 - 0.27 * j);
        float a = (j - 1.5) * 0.24;
        float2 on = float2(to.x * cos(a) - to.y * sin(a), to.x * sin(a) + to.y * cos(a));
        float2 q = float2(dot(m, on) - t * 0.3 * u, dot(m, float2(-on.y, on.x))) / (wide * float2(2.2, 3.1)) + 17.3 * j;
        float2 cell = floor(q);
        float life = t / (2.6 + 0.12 * u) + N.Hash(cell + 3.7), age = frac(life);
        float2 id = cell + 31.1 * floor(life);
        float there = saturate(6 * (cover * 34 * (1 + 1.6 * blown) - N.Hash(id + 11.9)) + 0.5);
        float2 r = (q - cell - 0.5 - 0.36 * (float2(N.Hash(id + 1.3), N.Hash(id + 5.1)) - 0.5)) * float2(2.2, 3.1);      // in widths of the crest
        r.x += 0.42 * r.y * r.y + 0.11 * N.At(m / (0.22 * wide)) + 0.2 * N.At(m / (0.7 * wide) + 9);
        float ends = saturate(1 - 2.6 * r.y * r.y), behind = 0.09 + 0.8 * age;
        float thick = (r.x > 0 ? saturate(1 - r.x / 0.035) : saturate(1 + r.x / behind)) * ends * smoothstep(0, 0.12, age) * saturate(1.3 - 1.25 * age);
        float near = saturate(wide / max(5 * w, 1e-4) - 0.5);
        foam += there * near * smoothstep(0.34, 0.95, thick * (0.62 + 0.75 * lace) + 0.42 * torn) * (0.35 + 0.65 * thick) * (1 - 0.6 * age) + 0.25 * cover * (1 - near);
    }
}
if (cover > 1e-4)
{
    // What is left of them: a thin veil in strips along the wind, more of it the harder it blows.
    float2 to = wind / max(u, 0.1);
    float2 q = float2(dot(m, to) / 5.5 - t * 0.06 * u / 5.5, dot(m, float2(-to.y, to.x)) / 0.8);
    float strip = N.At(q) + 0.6 * N.At(q * 2.3 + 11) + 0.7 * N.At(m / 37 + 3);
    foam += 0.30 * smoothstep(1.35 - 9 * cover, 2.1 - 9 * cover, strip) * saturate(0.25 / max(w, 1e-4) - 0.2);
}
float size = saturate(0.11 * u * saturate(fetch / 20000) + 0.6 * far.x);
float2 surf = 0;
if (Shape.w > 0 && d < 51 && size > 0.02)
{
    float2 out_ = 0;
    for (int k = 0; k < 4; ++k)
    {
        float2 to = float2(k == 0 ? 1 : k == 1 ? -1 : 0, k == 2 ? 1 : k == 3 ? -1 : 0);
        out_ += to * Map.SampleLevel(Material.Clamp_WorldGroupSettings, At + to * 0.0035, 0).z;
    }
    out_ /= max(length(out_), 1e-4);
    Breakers shore;
    shore.Set(m, d, out_, t, size, N);
    surf = float2(shore.foam, shore.moved);
    m += out_ * shore.moved;
}
if (surf.x > 0.01)
{
    // Old foam is a net around holes: bright where two patches of noise meet.
    float2 q = m + 0.5 * float2(N.At(m / 1.3), N.At(m / 1.3 + 7));
    float net = 1 - min(abs(N.At(q / 0.95) + 0.45 * N.At(q / 0.38 + 3)) * 4.2, 1);
    float small = 1 - min(abs(N.At(q / 0.33 + 9)) * 4, 1);
    foam += lerp(0.9 * surf.x * surf.x, smoothstep(1 - surf.x, 1.35 - surf.x, 0.65 * net + 0.35 * small) * saturate(0.25 + surf.x), saturate(0.4 / max(w, 1e-4) - 0.3));
}
// Waves too small to be seen one by one: some turn the sun to whoever looks and some do not, so its image breaks up into sparks.
float e = log2(max(3.2 * w, 0.02)), part = frac(e);
float2 glint = 0;
for (int i = 0; i < 2; ++i)
{
    float2 q = m / exp2(floor(e) + i) + 23.7 * (floor(e) + i);
    float turn = t * 1.7 + 6.2832 * N.At(q * 0.37 + 5);
    float2 one = float2(N.At(q), N.At(q + 19.3)), other = float2(N.At(q + 41.9), N.At(q + 67.1));
    glint += (i ? part : 1 - part) * (one * cos(turn) + other * sin(turn));
}
slope += glint * sqrt(0.5 * lost) * 1.3;
lost *= 0.45;
// Rain makes the surface dull.
lost += 0.02 * Now.y;
return float4(slope, saturate(foam), lost);
"""

LIFT = NOISE_PLAIN + WAVES + SURF + """
if (Shape.z <= 0) return 0;
float2 m = P.xy / 100;
float4 map = Shape.w > 0 ? Map.SampleLevel(Material.Clamp_WorldGroupSettings, At, 0) : float4(0.5, 0.5, 1, 1);
float d = map.z * 76 - 12, u = length(Sea.xy), t = Air.x;
float open = saturate(2 * map.w - 1), fetch = lerp(min(40, Shape.x), Shape.x, open * open);
float4 far = float4(Swell.x * open, Swell.yzw);
float inside = saturate(4 - 4 * length(m) / Shape.z);
float size = saturate(0.11 * u * saturate(fetch / 20000) + 0.6 * far.x);
float most = 0.02 * max(d, 0) + 8 * smoothstep(0.8, 1, map.z) + 1e-3;      // it is shallow near the shore, and no wave is higher than the water is deep
float up = Sum.Of(m, 0, 0, t, Sea.xy, fetch, far, 3.5 * Shape.y, N, Tile, Material.Wrap_WorldGroupSettings).z * saturate(d / 30) * inside;
up = most * tanh(up / most);
if (Shape.w > 0 && d < 20 && size > 0.02)
{
    float2 out_ = 0;
    for (int k = 0; k < 4; ++k)
    {
        float2 to = float2(k == 0 ? 1 : k == 1 ? -1 : 0, k == 2 ? 1 : k == 3 ? -1 : 0);
        out_ += to * Map.SampleLevel(Material.Clamp_WorldGroupSettings, At + to * 0.0035, 0).z;
    }
    out_ /= max(length(out_), 1e-4);
    Breakers shore;
    shore.Set(m, d, out_, t, size, N);
    up += shore.high;
}
return float3(0, 0, up * 100);
"""


def waves():
    """The picture of scripts/assets/waves.py."""
    task = unreal.AssetImportTask()
    for key, value in dict(filename=unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()) + "../build/noise/T_Waves.png", destination_path=FOLDER, destination_name="T_Waves", automated=True, save=True, replace_existing=True).items():
        task.set_editor_property(key, value)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    made = unreal.load_asset(f"{FOLDER}/T_Waves")
    made.set_editor_property("srgb", False)
    made.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    made.set_editor_property("mip_gen_settings", unreal.TextureMipGenSettings.TMGS_SIMPLE_AVERAGE)
    made.set_editor_property("never_stream", True)
    assets.save_loaded_asset(made)
    return made


def water():
    m = new_material("M_Water")
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_SINGLE_LAYER_WATER)
    at = lambda name, x, y: (node(m, "CollectionParameter", x, y, collection=WEATHER, parameter_name=name), "")
    flat = (node(m, "WorldPosition", -1300, 0, world_position_shader_offset=unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS), "")
    look = {"P": flat, "At": (node(m, "TextureCoordinate", -1300, 100), ""),
            "Map": (node(m, "TextureObjectParameter", -1300, 200, parameter_name="Map", texture=unreal.load_asset(WHITE), sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR), ""),
            "Tile": (node(m, "TextureObject", -1300, 300, texture=waves(), sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR), ""),
            "Swell": (node(m, "VectorParameter", -1300, 400, parameter_name="Swell", default_value=unreal.LinearColor(0, 60, 1, 0)), "RGBA"),
            "Shape": (node(m, "VectorParameter", -1300, 600, parameter_name="Shape", default_value=unreal.LinearColor(300000, 0, 0, 0)), "RGBA"), "Sea": at("Sea", -1300, 800)}
    body = (node(m, "VectorParameter", -1300, 1000, parameter_name="Body", default_value=unreal.LinearColor(0.01, 0.035, 0.05, 8)), "RGBA")
    seen = (custom(m, WATER, {**look, "Air": at("Air", -1300, 900), "Now": at("Now", -1300, 950)}, "FLOAT4", -900, 0), "")
    part = lambda code, kind, y, **more: custom(m, code, {"S": seen, **{k: v for k, v in more.items()}}, kind, -400, y)
    link = lib.connect_material_property
    link(part("return lerp(0.02, 0.75, S.z).xxx;", "FLOAT3", 0), "", unreal.MaterialProperty.MP_BASE_COLOR)
    link(part("return normalize(float3(-S.xy, 1));", "FLOAT3", 150), "", unreal.MaterialProperty.MP_NORMAL)
    m.set_editor_property("tangent_space_normal", False)
    # Small waves mirror as a rough surface does: alpha squared is the variance of their slopes; half of it, for Unreal's surfaces throw more light far aside than water does.
    link(part("return lerp(clamp(pow(0.5 * S.w, 0.25), 0.03, 0.75), 0.9, S.z);", "FLOAT1", 300), "", unreal.MaterialProperty.MP_ROUGHNESS)
    link(part("return lerp(0.25, 0.4, S.z);", "FLOAT1", 400), "", unreal.MaterialProperty.MP_SPECULAR)      # 2% straight down
    link(part("return S.z;", "FLOAT1", 500), "", unreal.MaterialProperty.MP_OPACITY)
    # Pure water takes the red, what is dissolved in it the blue; what floats in it throws light back. All per centimetre.
    out = node(m, "SingleLayerWaterMaterialOutput", 0, 800)
    takes = "float3 takes = float3(0.34, 0.065, 0.022) + float3(0.10, 0.20, 0.45) * max(1.6 / B.w - 0.04, 0);\n"
    absorbs = custom(m, takes + "return takes / 100;", {"B": body}, "FLOAT3", -400, 800)
    throws = custom(m, takes + "return takes * B.rgb * 9 / 100;", {"B": body}, "FLOAT3", -400, 950)
    for source, pin in ((throws, "ScatteringCoefficients"), (absorbs, "AbsorptionCoefficients"), (node(m, "Constant", -400, 1100, r=0.0), "PhaseG")):
        if not lib.connect_material_expressions(source, "", out, pin):
            raise RuntimeError(f"water: no pin {pin}")
    # Snow melts in water. The ground below does not know that it is under water, so its white is taken away here.
    bed = custom(m, "return lerp(1, float3(0.30, 0.27, 0.22), smoothstep(0, 0.5, Snow.x));", {"Snow": at("Snow", -700, 1150)}, "FLOAT3", -400, 1150)
    if not lib.connect_material_expressions(bed, "", out, "ColorScaleBehindWater"):
        raise RuntimeError("water: no pin ColorScaleBehindWater")
    now, before = (custom(m, LIFT, {**look, "Air": at(name, -1300, 1300 + 100 * k)}, "FLOAT3", -700, 1300 + 200 * k) for k, name in enumerate(("Air", "AirBefore")))
    either = node(m, "PreviousFrameSwitch", -400, 1300)
    assert lib.connect_material_expressions(now, "", either, "Current Frame") and lib.connect_material_expressions(before, "", either, "Previous Frame")
    link(either, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    finish(m)


puff()
water()
clouds()
ice()
glow()
wire()
marker("M_Marker", False)
marker("M_MarkerClear", True)
rain()
snow()
surface()
surface("M_Paint", paint=True)
surface("M_Wood", wood=True)
glass()
swept()
foliage()
foliage("M_Season", True)
terrain()
ground()
ground_map()
