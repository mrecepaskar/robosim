#pragma once

#include "CoreMinimal.h"
#include <atomic>
#include "Containers/Queue.h"
#include "HAL/Runnable.h"
#include "HAL/ThreadSafeBool.h"
#include "robosim/core.h"

DECLARE_LOG_CATEGORY_EXTERN(LogRobosim, Log, All);

/** UE_LOG, and the same line on the terminal in a Shipping build, where Unreal leaves all of its log out. */
#if NO_LOGGING
void RobosimPrint(const TCHAR* Verbosity, const FString& Line);
#define ROBOSIM_LOG(Verbosity, Format, ...) RobosimPrint(TEXT(#Verbosity), FString::Printf(Format, ##__VA_ARGS__))
#else
#define ROBOSIM_LOG(Verbosity, Format, ...) UE_LOG(LogRobosim, Verbosity, Format, ##__VA_ARGS__)
#endif

/** The core's functions, looked up in its shared library. */
struct FRobosimApi
{
#define ROBOSIM_FUNCTIONS(X) \
	X(rs_abi_version) X(rs_open) X(rs_close) X(rs_step) X(rs_set_paused) X(rs_paused) \
	X(rs_requested_rtf) X(rs_world_name) X(rs_sim_time_ns) X(rs_step_size_ns) X(rs_scene_version) \
	X(rs_entities) X(rs_visuals) X(rs_lights) X(rs_get_environment) X(rs_poses) X(rs_poses_at) X(rs_next_moment) \
	X(rs_mesh_load) X(rs_mesh_free) X(rs_cameras) X(rs_get_camera) X(rs_camera_wanted) X(rs_publish_image) X(rs_publish_side) X(rs_spawn) X(rs_remove) X(rs_set_pose) X(rs_save) X(rs_model_sdf) X(rs_change_sdf) X(rs_settings) X(rs_set_setting) X(rs_parts) X(rs_part_settings) X(rs_part_sdf) X(rs_walls_sdf) X(rs_walls_words) X(rs_add_part) X(rs_remove_part) X(rs_reset) X(rs_velocity) X(rs_set_sun) X(rs_set_weather) X(rs_set_wind) X(rs_get_wind) X(rs_gust) X(rs_wind_at) X(rs_air_at) X(rs_shower_map) X(rs_strips) X(rs_ground_map) X(rs_tell) X(rs_listen) X(rs_wind_graph) X(rs_top) X(rs_markers) X(rs_markers_free) X(rs_particles) X(rs_particles_free) X(rs_joints) X(rs_move_joint) X(rs_drives) X(rs_drive) X(rs_pull) X(rs_let_go) X(rs_raycast) \
	X(rs_mesh_instances) X(rs_mesh_levels) X(rs_mesh_glow) X(rs_mesh_finish) X(rs_mesh_water) X(rs_image_season) X(rs_heightmap_load) X(rs_heightmap_free) \
	X(rs_topics) X(rs_view_open) X(rs_view_read) X(rs_view_close) X(rs_view_keep) X(rs_view_samples) X(rs_watch_contacts) X(rs_contacts) X(rs_frames) X(rs_collect) X(rs_collect_trees) X(rs_collected) X(rs_tell_crashes)
#define X(Name) decltype(&::Name) Name = nullptr;
	ROBOSIM_FUNCTIONS(X)
#undef X

	bool Load(const FString& Path, FString& Error);
};

/** Owns the world and steps it on its own thread, paced to the wall clock. */
class FRobosimRunner : public FRunnable
{
public:
	FRobosimRunner(const FRobosimApi& InApi, FString InWorldFile, FString InConfigFile);
	virtual ~FRobosimRunner() override;

	/** Null until the world is open. Queries on it are safe from any thread. */
	rs_world* World() const { return Opened.load(); }
	bool HasFailed() const { return bFailed; }
	/** Seconds of simulation per second of wall time, over the last second. */
	double RealTimeFactor() const { return Rtf; }
	/** How fast the time shall go: 0 as the world asks for, below 0 as fast as it can. */
	std::atomic<double> Pace{0};
	double StepMilliseconds() const { return StepMs; }

	/** For films: the time stops at this nanosecond of the simulation until it is moved on, however long a picture takes. */
	std::atomic<int64> HoldAt{MAX_int64};
	/** Whether the time has come to HoldAt and stands. */
	bool IsHeld() const { return bHeld; }

	/** Runs `Edit` on the physics thread between two steps, in the order of the calls. */
	void Do(TFunction<void(rs_world*)> Edit) { Edits.Enqueue(MoveTemp(Edit)); }

	virtual uint32 Run() override;
	virtual void Stop() override { bStop = true; }

private:
	const FRobosimApi& Api;
	FString WorldFile, ConfigFile;
	std::atomic<rs_world*> Opened{nullptr};
	std::atomic<bool> bStop{false}, bFailed{false};
	std::atomic<double> Rtf{0}, StepMs{0};
	std::atomic<bool> bHeld{false};
	TQueue<TFunction<void(rs_world*)>, EQueueMode::Mpsc> Edits;
	FRunnableThread* Thread = nullptr;
};

/** ENU metres, right handed -> Unreal centimetres, left handed (y is mirrored). */
namespace RobosimFrames
{
	inline FVector Direction(const double* V) { return FVector(V[0], -V[1], V[2]); }
	inline FVector Position(const double* P) { return Direction(P) * 100.0; }
	inline FQuat Rotation(const double* Q) { return FQuat(-Q[1], Q[2], -Q[3], Q[0]); }
	inline FTransform Pose(const rs_pose& P) { return FTransform(Rotation(P.q), Position(P.p)); }
	inline rs_pose Pose(const FTransform& T)
	{
		const FVector P = T.GetLocation() / 100.0;
		const FQuat Q = T.GetRotation().GetNormalized();
		return {{P.X, -P.Y, P.Z}, {Q.W, -Q.X, Q.Y, -Q.Z}};
	}
}
