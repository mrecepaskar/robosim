/* robosim core: C interface.
 *
 * This header is the only thing a host (Unreal, a headless runner, a test)
 * may include. It has no C++ types on purpose: Unreal ships libc++ while the
 * robotics stack uses libstdc++, and the two cannot share C++ objects.
 *
 * Units: metres, seconds, radians. Frames: ENU world, FLU bodies.
 * Quaternions: w, x, y, z.
 *
 * Threading: call rs_step from one thread at a time. The query functions may
 * be called from any thread; they read the snapshot of the last finished step.
 */
#ifndef ROBOSIM_CORE_H
#define ROBOSIM_CORE_H

#include <stddef.h>
#include <stdint.h>

#define RS_API __attribute__((visibility("default")))
#define RS_ABI_VERSION 38

#ifdef __cplusplus
extern "C" {
#endif

typedef struct rs_world rs_world;
typedef uint64_t rs_id;

typedef enum { RS_MODEL = 1, RS_LINK = 2, RS_VISUAL = 3, RS_LIGHT = 4, RS_SENSOR = 5, RS_ACTOR = 6 } rs_kind;

typedef enum {
  RS_SHAPE_UNSUPPORTED = 0,
  RS_SHAPE_BOX,      /* size = x, y, z            */
  RS_SHAPE_SPHERE,   /* size = radius             */
  RS_SHAPE_CYLINDER, /* size = radius, length     */
  RS_SHAPE_PLANE,    /* size = x, y; normal = +z  */
  RS_SHAPE_MESH,     /* mesh = file, size = scale */
  RS_SHAPE_HEIGHTMAP /* mesh = image, size = x, y, highest; see rs_heightmap_load */
} rs_shape;

typedef struct {
  double p[3];
  double q[4];
} rs_pose;

typedef struct {
  rs_id id;
  rs_id parent; /* 0 when the parent is the world */
  int32_t kind; /* rs_kind */
  char name[128];
} rs_entity;

typedef struct {
  rs_id id;
  int32_t shape; /* rs_shape */
  /* A walking person has a mesh for every moment of its motion: rs_mesh_load(MESH:FRAME), from 0
   * on. rs_entity_pose tells which one is seen. 0 for all that keeps its shape. */
  uint32_t frames;
  int32_t still; /* belongs to a model that never moves */
  int32_t cast_shadows;
  double size[3];
  /* When has_material is 0, a mesh keeps the materials of its file. */
  int32_t has_material;
  float diffuse[4];
  float metallic, roughness;
  /* Image files, each may be empty. Normals are in OpenGL style (green up). A
   * roughness or metalness map replaces the number above. */
  char albedo_map[1024], normal_map[1024], roughness_map[1024], metalness_map[1024];
  char mesh[1024];
  char submesh[128];
  int32_t center_submesh;
  /* Heightmap only: points between the pixels, and where its centre lies in the visual. */
  int32_t sampling;
  double offset[3];
} rs_visual;

typedef enum { RS_LIGHT_POINT = 1, RS_LIGHT_SPOT, RS_LIGHT_DIRECTIONAL } rs_light_type;

typedef struct {
  rs_id id;
  int32_t type; /* rs_light_type */
  int32_t on, cast_shadows;
  float diffuse[3];
  float intensity;     /* SDF scale factor, 1 = nominal; not a physical unit */
  double range;        /* metres; point and spot */
  double direction[3]; /* unit vector in the light's own frame; spot and directional */
  double inner_angle, outer_angle; /* full cone angles, spot */
} rs_light;

/* In a world file: <robosim:weather visibility="300" rain="8" clouds="1" wet="1"
 * snow="0" snow_cover="0"/> inside
 * <world>. Laser beams lose strength in it like the light that reaches a camera. */
typedef struct {
  double visibility; /* metres; 0 = clear */
  double rain;       /* millimetres an hour */
  double clouds;     /* share of the sky, 0 to 1 */
  double wet;        /* the ground, 0 = dry to 1 = puddles; unless given, 1 when it rains. Of the wettest place, when it fell in showers */
  double snow;       /* falling, millimetres of water an hour: 1 is light, 5 heavy */
  double snow_cover; /* lying on what looks up, 0 to 1; unless given, 1 when it snows */
  double season;     /* the month with its share, 1 = begin of January, 10.5 = middle of October; trees follow it. 0 = not said:
                      * the `month` of the temperature, else summer. In a world file also spring, summer, autumn, winter */
} rs_weather;

/* In a world file: <robosim:wind speed="6" direction="270" turbulence="1" gust="4"/> inside <world>;
 * what is not given has the value in brackets. Propellers, wings, pitot tubes, rain and snow feel it, each at its
 * own place. All zero is calm; then the <wind> of the world counts, as in Gazebo. */
typedef struct {
  double speed;         /* m/s at `height`, the mean */
  double direction;     /* where it blows from, degrees like a compass: 0 = from +y, 90 = from +x (270) */
  double turbulence;    /* 0 = smooth, 1 = as usual for this wind over open ground, 2 = very rough (1) */
  double gust;          /* single gusts on top, m/s; 0 = none */
  double gust_every;    /* seconds between them, on average (20) */
  double gust_duration; /* seconds (4) */
  double height;        /* metres above z = 0 where the wind has this speed (10) */
  double roughness;     /* of the ground, metres: 0.0002 sea, 0.03 grass, 0.5 suburb, 1 town (0.03) */
  char record[512];     /* measured wind instead of speed and direction, again and again: a CSV file with time (s),
                         * speed (m/s), direction (degrees). See docs/wind.md */
} rs_wind;

/* One sheet or field of clouds, see docs/clouds.md. In a world file: <robosim:clouds cumulus_mediocris="0.4" cirrus_uncinus="0.3"/> inside <world>;
 * without it they are chosen by the weather, the month and the hour. */
#define RS_MAX_CLOUDS 4
typedef struct {
  char kind[32];     /* a name of src/cloud_kinds.inc, its map is assets/skies/KIND.png */
  int32_t level;     /* 0 low, 1 middle, 2 high: a thin sheet of ice */
  double cover;      /* share of the sky, 0 to 1 */
  double base, thick; /* metres above z = 0, and from there to its top */
  double period;     /* metres after which its map repeats */
  double takes;      /* light, per metre in its middle */
  double depth;      /* optical depth of the thickest place, level 2 */
  double drift[2];   /* metres that the wind at its height has carried it */
  double along;      /* the way that the x axis of its map shows, radians from +x */
  double lean[2];    /* metres that it leans for each metre up, east and north: a strong wind bends the towers */
} rs_cloud_layer;

typedef struct {
  float ambient[3], background[3];
  int32_t sky;         /* the world asks for a sky instead of the background colour */
  double time_of_day;  /* hours, 0 to 24; valid with sky */
  int32_t has_origin;  /* the fields below place the world origin on Earth */
  double latitude, longitude; /* degrees */
  double elevation;           /* metres */
  double heading;             /* degrees */
  rs_weather weather;         /* may change without a new scene version */
  double wind[3];             /* m/s, the mean wind of the moment at its height, world frame */
  double wind_drift[2];       /* metres that this wind has come so far: what floats has moved by it */
  double temperature;         /* degrees Celsius at z = 0 now */
  double lapse;               /* degrees less for each kilometre up */
  double humidity;            /* 0 to 1 */
  int32_t temperature_given;  /* the user has set it; then what falls is rain or snow by it, and `weather` tells it at z = 0 */
  double hour;                /* of the day, 0 to 24, as the temperature counts it */
  double sun[3];              /* along which way it shines now, unit vector; 0 0 0 without one. May move without a new scene version */
  double extinction;          /* what the weather takes from light, per metre: exp(-extinction * metres) is left */
  int32_t lightning;          /* a number of its own for each flash; 0: none yet, or no storm */
  double lightning_age;       /* seconds since it struck */
  double lightning_place[3];  /* metres, world frame */
  int32_t cloud_count;
  rs_cloud_layer clouds[RS_MAX_CLOUDS];
  int32_t shower;            /* which of the clouds rain or snow falls out of, only below its towers; -1: it falls everywhere alike */
  uint32_t shower_version;   /* of rs_shower_map */
  double shower_beside;      /* share of it that falls beside them all the same */
  double shower_lag[2];      /* metres that the drops stay behind their cloud for each metre that they fell */
  double grass[3];           /* 0 to 1, by the month and the usual temperature of the place: how much of the grass is asleep and pale in winter,
                              * dry in the heat of summer, fresh in spring; 0 0 0 without a month */
  uint32_t ground_version;   /* of rs_ground_map; 0: the ground is as wet and as white everywhere as `weather` says */
} rs_environment;

/* A camera that the host renders. It looks along +x of its own frame, z is up.
 * An RGB-D camera wants both images. */
typedef struct {
  rs_id id;
  int32_t color, depth; /* which images it wants */
  uint32_t width, height;
  double horizontal_fov;       /* radians; pixels are square */
  double near_clip, far_clip;  /* metres */
  double depth_near, depth_far; /* metres */
  double update_rate;          /* Hz, 0 = every rendered frame */
  char topic[256];             /* where the first image goes */
  /* A lens that sees more than one flat image can hold wants several, all of the size and
   * angle above and from the same place. 0: one image, straight ahead. Otherwise each is
   * turned by its quaternion w, x, y, z and goes to rs_publish_side. They must share one
   * exposure and need colour only. */
  uint32_t side_count;
  double sides[6][4];
  /* The settings of a real camera that only a host can follow. All may change at any time, together with the size and
   * the angle above; `version` grows then, see rs_get_camera. */
  uint32_t version;
  int32_t manual_exposure;     /* 0: the host finds the right brightness by itself, `stops` brighter */
  double stops;                /* with manual exposure: of the light in the scene in lux; -12 is right for a sunny day */
  double f_number, focus;      /* the depth of field; f_number 0: all is sharp; focus in metres, 0: far away */
  double sensor_width;         /* mm */
  double shutter;              /* seconds, for the blur of motion; 0: none   */
  double bloom, flare;         /* times the usual */
} rs_camera;

typedef enum {
  RS_IMAGE_RGB8 = 1, /* 3 bytes per pixel */
  RS_IMAGE_DEPTH32F  /* float metres along the viewing axis */
} rs_image_format;

/* One drawable part of a mesh. Counter-clockwise triangles, metres, z up. */
typedef struct {
  char name[128];
  size_t vertex_count, index_count;
  const float *positions; /* 3 per vertex */
  const float *normals;   /* 3 per vertex */
  const float *uvs;       /* 2 per vertex, NULL when the file has none */
  const uint32_t *indices;
  float diffuse[4];
  float metallic, roughness;
  char albedo_map[1024];
} rs_submesh;

typedef struct {
  size_t submesh_count;
  const rs_submesh *submeshes;
} rs_mesh;

/* One of many copies of a mesh; see rs_mesh_instances. */
typedef struct {
  float x, y, z; /* metres, in the frame of the visual */
  float yaw;     /* radians */
  float scale;
  float color[3]; /* times that of the material; only paint has it, see rs_mesh_finish */
} rs_instance;

/* A simpler mesh for the distance; see rs_mesh_levels. */
typedef struct {
  double distance; /* metres, for a copy with scale 1 */
  char mesh[1024]; /* empty: nothing is drawn from there on */
} rs_mesh_level;

/* A mesh that shines after sunset, such as the bulb of a street lamp or the windows of a house; see rs_mesh_glow. */
typedef struct {
  float color[3];
  float luminance; /* candela per square metre */
  float share;     /* of the copies that shine, 0 to 1: not every window is lit */
  float candela;   /* what each copy throws around it like a small lamp; 0: it only looks bright */
  float range;     /* metres that this light reaches */
  float at[3];     /* where the light sits, metres in the frame of a copy */
} rs_glow;

/* A ground texture. Each layer covers the ones before it where it applies: above
 * min_height (metres in the frame of the visual; the first applies everywhere), or,
 * when slope is not 0, where the ground is steeper than that. */
typedef struct {
  char diffuse[1024], normal[1024];
  double size; /* metres that one image covers */
  double min_height, fade;
  double slope; /* degrees */
} rs_ground_layer;

/* A regular grid of heights over size[0] x size[1] metres, centred on the visual's origin
 * plus offset. Row 0 lies at the lowest y, column 0 at the lowest x. The cell between
 * (x, y) and (x + 1, y + 1) is split along the line from (x, y) to (x + 1, y + 1). */
typedef struct {
  uint32_t columns, rows;
  const float *heights; /* metres */
  double size[2], offset[3];
  size_t layer_count;
  const rs_ground_layer *layers;
  char photo[1024]; /* a picture of the whole ground from above, north up, or empty */
  char fields[1024]; /* the map that tells what grows on it, see docs/grounds.md, or empty */
  double field_place[3]; /* west and north edge of its map and its size, metres of the world */
} rs_heightmap;

typedef struct {
  rs_id id;
  rs_pose pose;   /* world frame */
  uint32_t frame; /* see rs_visual */
} rs_entity_pose;

typedef struct {
  rs_id visual, model; /* what was hit, and its top-level model */
  double distance;     /* metres from the origin of the ray */
  double point[3];     /* world frame */
} rs_hit;

typedef struct {
  uint32_t abi_version;      /* set to RS_ABI_VERSION */
  const char *world_file;    /* SDF world, or the folder of a recording, which then plays; required */
  const char *server_config; /* system plugin list, NULL for the default */
  const char *record_folder; /* a new folder to record the run in, or NULL */
} rs_config;

/* From now on a crash says where it happened, on stderr and at the end of this file (or NULL), before it ends the program as it would have. */
RS_API void rs_tell_crashes(const char *file);
RS_API uint32_t rs_abi_version(void);

/* Returns NULL on failure; the reason is written to err. */
RS_API rs_world *rs_open(const rs_config *config, char *err, size_t err_size);
RS_API void rs_close(rs_world *world);

/* Advances the simulation by `steps` physics steps and blocks until done.
 * It never sleeps: pacing against the wall clock is the host's job.
 * While paused, or with steps = 0, one update runs with the clock stopped so
 * that edits still take effect. Returns 0 on success. */
RS_API int rs_step(rs_world *world, uint32_t steps);

/* Other programs can also pause through the /world/<name>/control service. */
RS_API void rs_set_paused(rs_world *world, int paused);
RS_API int rs_paused(const rs_world *world);

/* Speed asked for by the world file or a set_physics call; the host paces to it. */
RS_API double rs_requested_rtf(const rs_world *world);

RS_API const char *rs_world_name(const rs_world *world);
RS_API int64_t rs_sim_time_ns(const rs_world *world);
RS_API int64_t rs_step_size_ns(const rs_world *world);

/* Editing. Call these from the thread that calls rs_step, between steps. Each
 * one is applied before it returns, without advancing time, and works while
 * paused. Only top-level models can be edited. On failure the reason is
 * written to err. */

/* `source` is SDF or URDF text or a URI: model://x500, file:///a/model.sdf, /a/model.sdf, /a/robot.urdf,
 * /a/robot.urdf.xacro (which needs xacro on the PATH).
 * `name` may be NULL to keep the model's own; a number is added if it is taken.
 * `pose` may be NULL for the origin. A robot from a .urdf or .xacro file is put higher when parts of it
 * would be below that pose: their origin is often at the hip, and physics engines choke on a robot in the
 * ground. Returns the new model's id, 0 on failure. When it succeeds, err may hold a remark. */
RS_API rs_id rs_spawn(rs_world *world, const char *source, const char *name,
                      const rs_pose *pose, char *err, size_t err_size);
RS_API int rs_remove(rs_world *world, rs_id model, char *err, size_t err_size);
RS_API int rs_set_pose(rs_world *world, rs_id model, const rs_pose *pose, char *err,
                       size_t err_size);
/* The SDF text of a model, ready for rs_spawn, for copies and for undoing a
 * removal. Copies up to `capacity` bytes with the closing zero and returns the
 * length without it; 0 on failure. The pose in it is the one it was made with. */
RS_API size_t rs_model_sdf(rs_world *world, rs_id model, char *out, size_t capacity, char *err,
                           size_t err_size);
/* Changes to the text of a model. */
typedef struct {
  double scale;      /* 1 = as it is. Masses follow the volume. Refused for models with plugins */
  int32_t set_color; /* paints all surfaces; in a model with lights, colours those instead */
  float color[3];
  double brightness; /* factor for its lights, 1 = as they are */
} rs_change;
/* The text `sdf` with the change made to it, for rs_spawn; returned like rs_model_sdf. */
RS_API size_t rs_change_sdf(const char *sdf, const rs_change *change, char *out, size_t capacity, char *err,
                            size_t err_size);
/* A model of walls, for rs_spawn: words such as `name=room points="0,0 4,0 4,3 0,3" closed=yes height=2.6 thickness=0.15
 * openings="0:1.2:0.9:0:2.05 2:2:1.2:0.9:2.1"` (wall, how far along it, width, sill, top; with a sill a window with glass).
 * It stands at its first point. rs_walls_words gives the words back that the walls in `sdf` were made of, 0 when there
 * are none, to change and make them anew. Both return like rs_model_sdf. */
RS_API size_t rs_walls_sdf(const char *words, char *out, size_t capacity, char *err, size_t err_size);
RS_API size_t rs_walls_words(const char *sdf, char *out, size_t capacity);
/* What can be set in the text of a model without giving it another shape: masses, friction,
 * joints, sensors, lights and plugins. */
typedef struct {
  char path[128];  /* for rs_set_setting; valid for all texts that differ only in settings */
  char group[256]; /* what it belongs to, such as "sensor base_link::imu" */
  char name[256];  /* such as "imu.angular_velocity.x.noise.stddev" */
  char value[1024];
  char about[512]; /* what SDF says about it, or empty */
} rs_setting;
RS_API size_t rs_settings(const char *sdf, rs_setting *out, size_t capacity, char *err, size_t err_size);
/* The text with one setting changed, returned like rs_model_sdf. The inertia goes along with a mass. */
RS_API size_t rs_set_setting(const char *sdf, const char *path, const char *value, char *out, size_t capacity,
                             char *err, size_t err_size);
/* A model taken apart. */
typedef struct {
  char path[128];  /* for the functions below; valid for this text */
  char kind[32];   /* link, joint, visual, collision, sensor, light, plugin or model */
  char name[128];
  char detail[96]; /* the type of a joint, sensor or light, the shape of a visual or collision, the file of a plugin */
  int32_t parent;  /* its place in the list, -1: the model itself */
} rs_part;
RS_API size_t rs_parts(const char *sdf, rs_part *out, size_t capacity, char *err, size_t err_size);
/* All that can be set in one part, for rs_set_setting; "" is the model itself. What the text leaves out has an empty value and
 * its path a "+"; one that ends in "#shape" takes box, sphere, cylinder, capsule, cone, ellipsoid, plane or mesh. */
RS_API size_t rs_part_settings(const char *sdf, const char *path, rs_setting *out, size_t capacity, char *err, size_t err_size);
/* The text of a part, for a copy of it. These three are returned like rs_model_sdf. */
RS_API size_t rs_part_sdf(const char *sdf, const char *path, char *out, size_t capacity, char *err, size_t err_size);
/* The model with one more part, or several, in the part at `path`. A name that is taken gets a number. */
RS_API size_t rs_add_part(const char *sdf, const char *path, const char *part, char *out, size_t capacity, char *err, size_t err_size);
/* The model without a part; with a link go its joints. */
RS_API size_t rs_remove_part(const char *sdf, const char *path, char *out, size_t capacity, char *err, size_t err_size);
/* Lets the world's directional light shine along `direction`, world frame, not (0, 0, 0). */
RS_API int rs_set_sun(rs_world *world, const double direction[3], char *err, size_t err_size);
RS_API int rs_set_weather(rs_world *world, const rs_weather *weather, char *err, size_t err_size);
/* Fails without changing anything when a value is not valid or the recording cannot be read. */
RS_API int rs_set_wind(rs_world *world, const rs_wind *wind, char *err, size_t err_size);
RS_API void rs_get_wind(const rs_world *world, rs_wind *out);
/* One gust now, on top of everything. */
RS_API int rs_gust(rs_world *world, double speed, double duration, char *err, size_t err_size);
/* The velocity of the air at a place now, turbulence included, world frame. May be called from any thread. */
RS_API void rs_wind_at(const rs_world *world, const double place[3], double out[3]);
/* The air at a place now. */
typedef struct {
  double temperature; /* degrees Celsius */
  double pressure;    /* Pa */
  double density;     /* kg/m3 */
  double humidity;    /* 0 to 1 */
  double rain, snow;  /* millimetres of water an hour: below 0 degrees only snow falls, above 2 only rain;
                         warm air above cold air makes freezing rain */
  double wind[3];     /* m/s, world frame */
  double extinction;  /* what fog, rain and snow take from light here, per metre */
  double wet, snow_cover; /* of the ground below, 0 to 1 */
} rs_air;
/* May be called from any thread. */
RS_API void rs_air_at(const rs_world *world, const double place[3], rs_air *out);
/* How hard it rains below the cloud `shower` of rs_environment, 0 to 255 for 0 to what was asked for: RS_SHOWER_SIDE rows of as many numbers for
 * one period of its map, along the axes of the map. Returns 0 when there is none. */
#define RS_SHOWER_SIDE 64
RS_API int rs_shower_map(const rs_world *world, uint8_t *out);
/* Where the ground is wet and where snow lies after showers, 0 to 255 for 0 to 1: RS_GROUND_SIDE rows from south to north of as many pairs (wet, snow)
 * from west to east, RS_GROUND_STEP metres apart, around the origin of the world. Beyond it goes on as at its rim. Returns 0 when it is alike everywhere. */
#define RS_GROUND_SIDE 128
#define RS_GROUND_STEP 100.0
RS_API int rs_ground_map(const rs_world *world, uint8_t *out);
/* Settings as words, such as rs_tell(world, "temperature", "ground=-5", ...): the same as the services
 * /world/NAME/WHAT/set take. WHAT is wind, weather, temperature ... see docs/services.md. What is not named stays, an
 * empty text only asks. The answer is what counts then, as words again. Returns 0, or -1 with the reason in `answer`.
 * May be called from any thread; it counts from the next step on, also while paused. */
RS_API int rs_tell(rs_world *world, const char *what, const char *words, char *answer, size_t answer_size);

/* What a person at `head` hears, looking along +x with +y to the left: the next `frames` pairs of samples for the left
 * and the right ear, -1 to 1, 48000 a second. In the time of the wall, silent while the simulation stands. May be called
 * from a thread of its own. See docs/sound.md. */
RS_API void rs_listen(rs_world *world, const rs_pose *head, float *stereo, size_t frames);
/* A curve of speed (m/s) and direction (degrees it blows from): the whole recording when one plays, or else the last
 * minute at the reference height. `span` gets its length in seconds, `now` the present in it. */
RS_API void rs_wind_graph(const rs_world *world, uint32_t points, float *speed, float *direction, double *span, double *now);
/* Writes the world as it is now, edits included, to an SDF file. */
RS_API int rs_save(rs_world *world, const char *path, char *err, size_t err_size);

/* Increases whenever an entity is added or removed, or the sun turned. */
RS_API uint64_t rs_scene_version(const rs_world *world);

/* These copy up to `capacity` items and return the total available. */
RS_API size_t rs_entities(const rs_world *world, rs_entity *out, size_t capacity);
RS_API size_t rs_visuals(const rs_world *world, rs_visual *out, size_t capacity);
RS_API size_t rs_lights(const rs_world *world, rs_light *out, size_t capacity);
RS_API size_t rs_cameras(const rs_world *world, rs_camera *out, size_t capacity);
/* One camera as it is now. Returns 0, or -1 when there is none of this id. Cheap enough for every picture. */
RS_API int rs_get_camera(const rs_world *world, rs_id camera, rs_camera *out);
RS_API void rs_get_environment(const rs_world *world, rs_environment *out);
/* All poses in one call come from the same step; its time goes to sim_time_ns. */
RS_API size_t rs_poses(const rs_world *world, rs_entity_pose *out, size_t capacity,
                       int64_t *sim_time_ns);
/* The poses at any moment of the last 128 steps, found between the two steps around it, so that pictures move evenly
 * however their times fall among the steps. A moment outside gives the nearest one; its time goes to sim_time_ns. */
RS_API size_t rs_poses_at(const rs_world *world, int64_t moment_ns, rs_entity_pose *out, size_t capacity,
                          int64_t *sim_time_ns);
/* For a window: the moment that its next picture has to show, `passed` seconds after the last one. It goes evenly, a few
 * milliseconds behind the last step. From one thread. */
RS_API int64_t rs_next_moment(rs_world *world, double passed);

/* Heights of the highest drawn surface over a grid of columns * rows points, in rows along x
 * from (x, y) on, -1e30 where there is none. For whoever needs to know where rain and snow fall: trees do not count,
 * and below water it is the bed: what lies there is the same all over, near a viewer and far away. Returns 0 when it succeeds. May be called from any thread; keeps rs_raycast waiting for a
 * row at most. */
RS_API int rs_top(const rs_world *world, double x, double y, double step, uint32_t columns, uint32_t rows, float *out);

/* Finds the first drawn surface along a ray; returns 1 on a hit. Exact down to
 * the triangle. May be called from any thread. The first call after new models
 * came reads their meshes, which can take a moment. */
RS_API int rs_raycast(const rs_world *world, const double origin[3], const double direction[3],
                      double max_distance, rs_hit *hit);

/* True while somebody listens to one of the camera's topics. For a camera with a trigger it is
 * true once after each trigger, so draw an image when it says so. */
RS_API int rs_camera_wanted(const rs_world *world, rs_id camera);
/* Publishes a rendered image and its camera_info. Rows are tightly packed, top
 * row first, in the size of the rs_camera. sim_time_ns must be the time of the
 * poses that were drawn. May be called from any thread. */
RS_API int rs_publish_image(rs_world *world, rs_id camera, int32_t format, int64_t sim_time_ns,
                            const void *pixels, size_t size, char *err, size_t err_size);
/* One of the images of a camera with sides; the last one of a time sends the whole. */
RS_API int rs_publish_side(rs_world *world, rs_id camera, uint32_t side, int64_t sim_time_ns, const void *rgb,
                           size_t bytes, char *err, size_t err_size);

/* Reads a mesh file (dae, stl, obj, glb, ...) so that the host needs no importer.
 * Pass the mesh, submesh and center_submesh fields of an rs_visual; submesh may
 * be NULL or empty for the whole file. May be called from any thread.
 * Returns NULL on failure. The scale in rs_visual is not applied. */
RS_API const rs_mesh *rs_mesh_load(const char *file, const char *submesh, int center_submesh,
                                   char *err, size_t err_size);
RS_API void rs_mesh_free(const rs_mesh *mesh);

/* A forest is one mesh drawn many times: when a text file with the name of the mesh
 * plus ".instances" lies beside it, each line of it (x y z yaw scale, and r g b if it
 * has a colour of its own) stands for one copy, and the mesh is not drawn at the origin. Copies up to `capacity` items and
 * returns the total; 0 means a usual mesh. LiDARs see the copies too. */
RS_API size_t rs_mesh_instances(const char *mesh_file, rs_instance *out, size_t capacity);

/* For pictures only: a text file with the name of the mesh plus ".levels" names simpler
 * meshes for the distance. Each line holds the distance in metres and a file beside the
 * mesh, or "-" for nothing at all. */
RS_API size_t rs_mesh_levels(const char *mesh_file, rs_mesh_level *out, size_t capacity);

/* For pictures only: a text file with the name of the mesh plus ".glow" makes it shine after sunset. It holds
 * `r g b luminance share`, and `candela range x y z` when it lights what is around it. Returns 1 when there is one. */
RS_API int rs_mesh_glow(const char *mesh_file, rs_glow *out);

typedef enum {
  RS_FINISH_PLAIN = 0,
  RS_FINISH_PAINT = 1, /* the paint of a car: clear varnish over the colour */
  RS_FINISH_GLASS = 2, /* one sees through it */
  RS_FINISH_WATER = 3  /* a sea, a lake or a river, see rs_mesh_water */
} rs_finish;

/* For pictures only: a text file with the name of the mesh plus ".finish" holds `paint`, or `glass` and how much of what lies
 * behind it is hidden, 0 to 1 (written to `hidden`, 0.3 when nothing is said). */
RS_API rs_finish rs_mesh_finish(const char *mesh_file, float *hidden);

/* Open water, for pictures: the ".finish" file of its mesh starts with `water`, and then has any of these, each with its numbers.
 * The colour of the visual is that of deep water. Its albedo map holds numbers over the whole mesh: red and green how the water flows
 * (0.5: not at all, 0 and 1: 4 m/s towards -x/-y and +x/+y), blue how far the shore is (0: 12 m inland, 1: 64 m out or more), alpha how open the
 * water is to wind and swell: 1 the sea, 0.5 a pond or a river; from 0.5 to 0 it is a river that is more and more white with air. Waves come from the wind of the world. */
typedef struct {
  float clear;        /* `clear`: metres down to which one sees a white disc; 8 */
  float fetch;        /* `fetch`: metres over which the wind can raise waves; 300000, a sea */
  float swell[3];     /* `swell`: waves from far away: height and length in metres, and where they run to, degrees from x to y; none */
  float step, reach;  /* `mesh`: metres between its points, and how far from the middle that holds: there the surface moves; 0: nowhere */
} rs_water;
/* Returns 1 when the mesh is water. */
RS_API int rs_mesh_water(const char *mesh_file, rs_water *out);

/* A tree through the year. All times are months as in rs_weather.season. */
typedef struct {
  char picture[1024];    /* red: which leaf this is, 0 to 1; green: how near to its veins; blue, alpha: the bare twigs, light and cover */
  char bloom[1024];      /* flowers with their cover, or "" */
  double out[2];         /* the first and the last leaf opens */
  double turn[2], fall[2]; /* leaves change their colour, and fall; 0: evergreen */
  double flower[2];      /* the first flower opens, the last one falls */
  double late;           /* share of the dead leaves that stay until spring */
  float autumn[3][3];    /* linear colours leaves go through */
  float twig[3];
} rs_season;

/* A text file with the name of a leaf image plus ".season" says how it changes. Returns 1 when there is one. */
RS_API int rs_image_season(const char *image_file, rs_season *out);

/* The ground of a visual with RS_SHAPE_HEIGHTMAP. Returns NULL on failure. */
RS_API const rs_heightmap *rs_heightmap_load(const rs_world *world, rs_id visual, char *err,
                                             size_t err_size);
RS_API void rs_heightmap_free(const rs_heightmap *heightmap);

/* Training data: from now on the colour pictures of all cameras go to files in a new `folder`, one every
 * `every` seconds of simulation (0: all), each with labels for YOLO and COCO, a mask of the things in it,
 * and depth. The host has to draw what rs_poses gave it last when rs_camera_wanted says so. NULL for the
 * folder ends it and waits until all is written. See docs/dataset.md. */
RS_API int rs_collect(rs_world *world, const char *folder, double every, char *err, size_t err_size);
/* From the next rs_collect on, trees and bushes up to so many metres from a camera are things of their own, each with its
 * species, height, and the widths of crown and trunk. 0, as at the start: they belong to the landscape. */
RS_API void rs_collect_trees(rs_world *world, double metres);
/* Pictures written so far. */
RS_API uint64_t rs_collected(const rs_world *world);

/* Topics. A view listens to one of them and makes its messages fit for people. */
typedef struct {
  char name[256], type[128];
} rs_topic;

typedef enum {
  RS_VIEW_NOTHING, /* no message yet */
  RS_VIEW_TEXT,
  RS_VIEW_IMAGE, /* depth and heat are scaled to grey from the lowest to the highest value */
  RS_VIEW_POINTS /* what a LiDAR hit */
} rs_view_kind;

/* One number of a message, such as linear_acceleration.z or pose[base_link].position.x: elements of
 * a list go by their name when they have one. A quaternion also has roll, pitch and yaw, in degrees. */
typedef struct {
  char name[160];
  double value;
} rs_number;

typedef struct {
  double time; /* seconds of simulation: of the message's header, or when it came */
  double value;
} rs_sample;

typedef struct {
  int32_t kind;
  uint64_t messages; /* received so far */
  double rate;       /* messages per second of wall time, lately */
  const char *type;  /* of the messages */
  const char *text;  /* the message, or what there is to say about the image or the points */
  uint32_t width, height;
  const uint8_t *rgba; /* rows tightly packed, from the top */
  size_t point_count;
  const float *points; /* x, y, z in metres, world frame */
  size_t number_count; /* the numbers of a message that is text */
  const rs_number *numbers;
} rs_view_data;

typedef struct rs_view rs_view;

/* Marks that programs draw into the scene with the service /marker of Gazebo. */
typedef enum {
  RS_MARKER_SOLID = 1, /* points: triangles, three each */
  RS_MARKER_LINES,     /* points: from, to */
  RS_MARKER_POINTS,
  RS_MARKER_TEXT       /* `size` is the height of the letters */
} rs_marker_kind;
typedef struct {
  uint64_t id;     /* the same while a program changes one marker */
  uint64_t shape;  /* equal for equal points */
  int32_t kind;    /* rs_marker_kind */
  int32_t for_all; /* cameras of robots see it, too */
  rs_id parent;    /* the pose is relative to this entity; 0 = the world */
  rs_pose pose;
  double scale[3]; /* of the points */
  double size;     /* metres */
  float color[4];
  size_t point_count;
  const float *points; /* x, y, z each */
  const float *colors; /* r, g, b, a for each point, or null */
  const char *text;
} rs_marker;
typedef struct {
  uint64_t version;
  size_t count;
  const rs_marker *markers;
} rs_marker_set;
/* All markers, or null when nothing changed since the set with the version `seen` (0 = none). */
RS_API const rs_marker_set *rs_markers(const rs_world *world, uint64_t seen);
RS_API void rs_markers_free(const rs_marker_set *set);

/* What machines leave behind in the fields: a strip on which standing corn is now stubble, or stubble is ploughed. In a model
 * <robosim:works width="5.4" at="4.2" makes="stubble"/>, or `soil`; at: metres before its origin where the tool is. In a world, for what
 * was done before it begins: <robosim:worked points="0,0 200,0" width="5.4" makes="soil"/>. */
typedef enum { RS_STRIP_STUBBLE = 1, RS_STRIP_SOIL = 2 } rs_strip_makes;
typedef struct {
  double a[2], b[2]; /* its middle line, metres of the world */
  double width;
  int32_t makes;
} rs_strip;
#define RS_STRIPS 128 /* the oldest are given up when there are more */
/* Fills at most `most`, the oldest first, and returns how many there are; `out` and `version` may be null. The version changes with them.
 * May be called from any thread. */
RS_API uint32_t rs_strips(const rs_world *world, rs_strip *out, uint32_t most, uint64_t *version);

/* Smoke, dust and fog from the <particle_emitter> of a world. */
typedef struct {
  double p[3];    /* world frame */
  float size[2];  /* metres, always facing the eye */
  float age;      /* 0 ... 1 of its life */
  float color[4];
  uint32_t seed;  /* stays the same; for a look of its own */
} rs_particle;
typedef struct {
  rs_id id;
  char texture[1024]; /* or empty */
  double scatter;            /* the part of the rays of a sensor that it can send back */
  size_t count;
  const rs_particle *particles; /* the oldest first */
} rs_emitter;
typedef struct {
  uint64_t version;
  size_t count;
  const rs_emitter *emitters;
} rs_particle_set;
/* All particles, or null when nothing changed since the set with the version `seen` (0 = none). */
RS_API const rs_particle_set *rs_particles(const rs_world *world, uint64_t seen);
RS_API void rs_particles_free(const rs_particle_set *set);

/* By hand, while the world runs. All of these may be called from any thread. */
typedef struct {
  rs_id id, model; /* the top-level model */
  char name[128];
  int32_t slides;  /* metres instead of radians */
  int32_t endless; /* without limits: it is given a speed, not a place */
  double lower, upper, position;
  int32_t held; /* by rs_move_joint */
  double target;
} rs_joint;
typedef enum { RS_JOINT_FREE = 0, RS_JOINT_HOLD = 1 } rs_joint_move;
/* The joints of a model that a person can move; those of its wheels and rotors that its own
 * systems turn are left out. The positions are kept up to date for the model asked for last. */
RS_API size_t rs_joints(rs_world *world, rs_id model, rs_joint *out, size_t capacity);
/* Brings a joint to `value` (its speed, when it is endless) and holds it there, or frees it. When
 * the model has a JointPositionController for it, that gets the value on its topic. */
RS_API int rs_move_joint(rs_world *world, rs_id joint, int32_t how, double value, char *err, size_t err_size);

typedef enum { RS_DRIVE_NONE = 0, RS_DRIVE_GROUND = 1, RS_DRIVE_AIR = 2 } rs_drive_kind;
/* Whether a system of the model listens to a velocity (gz.msgs.Twist), such as DiffDrive. */
RS_API int32_t rs_drives(const rs_world *world, rs_id model);
/* Sends it one: metres and radians per second, x forward. It drives on until the next one. */
RS_API int rs_drive(rs_world *world, rs_id model, const double linear[3], const double angular[3], char *err,
                    size_t err_size);

/* Pulls at the point of a visual or link (world frame, when it is grabbed) towards `target`, as
 * with a spring, until rs_let_go. Later calls for the same entity only move the target. */
RS_API int rs_pull(rs_world *world, rs_id entity, const double point[3], const double target[3]);
RS_API void rs_let_go(rs_world *world);

/* For programs that control a robot step by step, such as learning. Call these from the thread that
 * calls rs_step, between steps. */
typedef struct {
  rs_id id;
  char name[128];
  int32_t slides;       /* metres and newtons instead of radians and newton metres */
  double lower, upper, strongest; /* may be infinite */
  double position, velocity;
} rs_axis;
/* Every joint of a top-level model that turns or slides, as it is after the last step. */
RS_API size_t rs_axes(rs_world *world, rs_id model, rs_axis *out, size_t capacity);
/* Pushes a joint in every step from now on, until another effort is given. */
RS_API int rs_push_axis(rs_world *world, rs_id joint, double effort, char *err, size_t err_size);
/* Puts a joint somewhere with a velocity, with the next step that runs. */
RS_API int rs_place_axis(rs_world *world, rs_id joint, double position, double velocity, char *err, size_t err_size);
/* The velocity of a model's first link, world frame, metres and radians per second. */
RS_API int rs_velocity(rs_world *world, rs_id model, double linear[3], double angular[3]);
/* Gives a model that nothing holds this velocity with the next step that runs; then it goes on by itself. */
RS_API int rs_set_velocity(rs_world *world, rs_id model, const double linear[3], const double angular[3], char *err, size_t err_size);
/* Everything back to the start, with the time 0. Ids stay the same, except of what was added since. */
RS_API int rs_reset(rs_world *world, char *err, size_t err_size);

/* Where bodies touch. */
typedef struct {
  rs_id models[2]; /* top-level models */
  double point[3], normal[3]; /* world frame; the normal points at the first model */
  double force[3]; /* on the first model, newtons, world frame */
  double depth;    /* metres that they overlap */
} rs_contact;
/* Collects contacts from the next step on, or stops. It costs time in every step. */
RS_API void rs_watch_contacts(rs_world *world, int on);
RS_API size_t rs_contacts(const rs_world *world, rs_contact *out, size_t capacity);

typedef enum { RS_FRAME_LINK = 1, RS_FRAME_JOINT, RS_FRAME_MASS, RS_FRAME_SENSOR, RS_FRAME_COLLISION } rs_frame_kind;
typedef struct {
  rs_id id; /* the link, joint or sensor; of a mass its link */
  int32_t kind; /* rs_frame_kind */
  char name[128];
  rs_pose pose;   /* world frame; of a mass: its centre and principal axes */
  double axis[3]; /* of a joint, in its frame; 0 0 0 when it has none */
  double mass, size[3]; /* kilograms, and the box that would have the same inertia; of a collision as in rs_visual, but a sphere
                         * has three radii and a cylinder the height of its round ends as the third */
  int32_t shape;        /* of a collision: rs_shape */
  char mesh[512];       /* and its file */
} rs_frame;
/* Of one top-level model. They follow from the next step on, for the model asked for last. */
RS_API size_t rs_frames(rs_world *world, rs_id model, rs_frame *out, size_t capacity);

/* Topics that somebody publishes now, by name. Returns their number. */
RS_API size_t rs_topics(const rs_world *world, rs_topic *out, size_t capacity);
RS_API rs_view *rs_view_open(const rs_world *world, const char *topic, char *err, size_t err_size);
/* The newest message. What it points to lasts until the next read of this view or its end. */
RS_API const rs_view_data *rs_view_read(rs_view *view);
/* Keeps this number of every message from now on, or forgets it. */
RS_API void rs_view_keep(rs_view *view, const char *number, int keep);
/* The newest of what is kept that fit, the oldest first. Returns how many are kept. */
RS_API size_t rs_view_samples(rs_view *view, const char *number, rs_sample *out, size_t capacity);
RS_API void rs_view_close(rs_view *view);

#ifdef __cplusplus
}
#endif
#endif
