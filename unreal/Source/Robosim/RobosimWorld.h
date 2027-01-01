#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "GameFramework/Actor.h"
#include "RobosimCore.h"
#include "RobosimLightning.h"
#include "RobosimMarkers.h"
#include "RobosimSpin.h"
#include "RobosimParticles.h"
#include "RobosimWeather.h"
#include "RobosimWorld.generated.h"

class UPointLightComponent;
class UMaterialInterface;
class UDirectionalLightComponent;
class URobosimCapture;
class UStaticMesh;
class UStaticMeshComponent;
class UTexture2D;

/** Draws the core's world: builds the scene when it changes, moves it every frame. */
UCLASS()
class ARobosimWorld : public AActor
{
	GENERATED_BODY()

public:
	ARobosimWorld();
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void Tick(float DeltaSeconds) override;

	/** Closes the world and opens another one. */
	void OpenWorld(const FString& File);
	const FString& GetWorldFile() const { return WorldFile; }

	/** Runs `Edit` between two steps; it returns an error or nothing. `Done` gets that on the game thread. */
	using FEdit = TFunction<FString(const FRobosimApi&, rs_world*)>;
	void Do(FEdit Edit, TFunction<void(const FString& Error)> Done = nullptr);
	bool IsPaused() const;

	/** The window draws no more pictures than this a second, 0: as many as it can. Films and datasets take the time they need. */
	int32 MostFrames = 60;

	struct FHit { FString Model; FVector Point; bool bGround = false; rs_id Visual = 0; };
	/** The first drawn surface along a ray, in Unreal's frame. */
	bool Raycast(const FVector& Origin, const FVector& Direction, FHit& Out) const;
	/** The top-level models, sorted by name. */
	const TArray<FString>& ModelNames() const { return Names; }
	/** Box around all parts of a model, in the model's frame. Not valid for a ground. */
	FBox ModelBox(const FString& Name) const;
	/** Draws a model like thin glass or as the edges of its triangles, for a look at what is inside; robots' cameras see it so, too. */
	enum class EDress { Solid, Glass, Wire };
	void Dress(const FString& Name, EDress As);
	EDress DressOf(const FString& Name) const;

	/** Where anything with an id is now. */
	const FTransform* PoseOfId(rs_id Id) const { return PoseOf.Find(Id); }
	rs_id IdOfModel(const FString& Name) const { const rs_id* Id = Models.Find(Name); return Id ? *Id : 0; }
	/** Of a sensor that is called MODEL/SENSOR. */
	rs_id IdOfSensor(const FString& Name) const { const rs_id* Id = SensorOf.Find(Name); return Id ? *Id : 0; }
	int32 NumParticles() const { return Particles ? Particles->Num() : 0; }
	UTexture2D* LoadTexture(const FString& File, bool bColor);
	class UTexture2DArray* LoadPictures(const FString& Folder, const TCHAR* Kind, bool bColor); // 0_KIND.png, 1_KIND.png and so on
	int32 NumMarkers() const { return Markers ? Markers->Num() : 0; }
	bool HasLamps(const FString& Name) const { const rs_id* Id = Models.Find(Name); return Id && Lamps.Contains(*Id); }
	/** Along which way the sun shines, in SDF's frame; false when the world has none. */
	bool SunWay(FVector& Out) const { Out = SunDirection; return bHasSun; }

	/** Visibility in metres, rain in mm/h, clouds and wetness from 0 to 1. */
	rs_weather GetWeather() const;
	rs_wind GetWind() const;
	rs_environment GetEnvironment() const;
	rs_air AirAt(const FVector& Place) const; // in Unreal's frame
	/** Settings as words, see rs_tell. False with the reason in `Answer`. */
	bool Tell(const char* What, const FString& Words, FString& Answer) const;

	/** World transform of a top-level model; false if there is no such model. */
	bool FindModel(const FString& Name, FTransform& Out) const;
	const FRobosimApi& GetApi() const { return Api; }
	const FRobosimRunner* GetRunner() const { return Runner.Get(); }
	void SetPace(double Pace) { if (Runner) Runner->Pace = Pace; }
	double SimSeconds() const { return SimTime * 1e-9; }
	int64 SimNanoseconds() const { return SimTime; }

	/**
	 * For a video the simulation waits for the pictures: each one shows its own exact moment, however long it takes to draw.
	 * With more than one sample a frame is the mean of so many pictures, spread over the half of its time in which the shutter is open.
	 * `Slow` times as many frames to a second make a slow motion.
	 */
	static constexpr int32 kFilmRate = 60, kFilmSamples = 4;
	void StartFilm(int32 InSamples, int32 Slow);
	bool IsFilm() const { return bFilm; }
	/** How far from the camera plants still move, cm: in a film as far as one can see it, in the window as far as it costs little. */
	float SwayReach() const { return bFilm || bCollects ? 32000 : 14000; }
	int32 FilmSamples() const { return Samples; }
	/** The frame and the picture of it that this tick shows. The picture is -1 while the time stands. */
	int64 FilmFrame() const { return FilmTick / Samples; }
	int32 FilmSample() const { return bFilmNew ? int32(FilmTick % Samples) : -1; }
	int64 FilmTime(int64 Tick) const { return (Tick / Samples * 2 * Samples + Tick % Samples) * 1000000000 / (2 * Samples * FilmRate); }
	/** The next picture is the first one at or after this time of the simulation, which hurries there: so many times real time, or as fast as it can (-1). */
	void SkipFilmTo(double Seconds, double Pace);
	/**
	 * A tree has simpler meshes for the distance. In a take of a film whose way is known, each one keeps a single mesh from the first picture to the
	 * last: the one for the place where the camera comes nearest to it. `Way`: where the eye goes, and in W how much longer than that of
	 * the standard view (60 degrees) its lens is. Empty: the meshes change with the distance again.
	 */
	void HoldTrees(const TArray<FVector4>& Way);
	/** The cameras take training data, or no longer: trees then go over into simpler ones only far away. */
	void Collect(bool bNow);
	/** When the shutter opened for this frame. */
	double FilmOpened() const { return FilmTime(FilmFrame() * Samples) * 1e-9; }

	// The one sun of the level. Takes its direction from the world's directional light.
	UPROPERTY() TObjectPtr<UDirectionalLightComponent> Sun;
	UPROPERTY() TObjectPtr<UDirectionalLightComponent> Moon;

private:
	struct FCamera
	{
		rs_camera Spec;
		TArray<URobosimCapture*, TInlineAllocator<2>> Captures; // kept alive by Captures below
		int64 LastShot = -1;
		int32 Waking = 0; // images that are still to be drawn for nobody
		float Bias = 1e9f; // of the weather, as the captures have it
		FVector LastPlace = FVector::ZeroVector;
		FVector Speed = FVector::ZeroVector; // m/s, between its last two images
	};

	void StartWorld();
	void Clear();
	void Rebuild();
	void BuildLights();
	/** Forgets the old light for some pictures; without bStart it counts them. */
	void Relight(bool bStart);
	int32 Relighting = 0;
	void MoveSun(const FVector& Way); // of its light, in SDF's frame
	/** Street lamps and windows: how bright the materials shine, and real lights at the copies next to whoever looks. */
	void ShineAtNight(const FVector& Eye);
	void BuildCameras();
	void LimitFrames() const;
	void AddCaptures(FCamera& Camera, USceneComponent* Mount);
	void RemoveCaptures(FCamera& Camera);
	void ShootCameras(const FVector& Eye); // where the window looks from
	int32 Settling = 0; // pictures that are still to be drawn of the moment at which the world stands
	/** Shows walking people as they are now, in RobosimActors.cpp. */
	void MoveActors();
	UStaticMesh* ActorFrame(const FString& Mesh, uint32 Frame);
	UStaticMeshComponent* BuildVisual(const rs_visual& Visual);
	/** The ground in tiles, in RobosimTerrain.cpp; the tiles hang on the component that is returned. */
	USceneComponent* BuildTerrain(const rs_visual& Visual);
	UStaticMesh* LoadMesh(const rs_visual& Visual);
	void FillMesh(UStaticMesh& Mesh, struct FMeshDescription& Description, const rs_mesh& Source);
	UMaterialInterface* MakeMaterial(const float* Diffuse, float Metallic, float Roughness, const char* ColorMap,
		const char* NormalMap = "", const char* RoughnessMap = "", const char* MetalnessMap = "", bool bGround = false);
	bool bStill = false; // the visual that is being built never moves; water can stand on it
	rs_finish Finish = RS_FINISH_PLAIN; // of that visual, and how much its glass hides
	rs_water Water{}; // of that visual, when it is water
	float Hidden = 0;

	FRobosimApi Api;
	FString WorldFile, ConfigFile;
	TQueue<TFunction<void()>, EQueueMode::Mpsc> Finished; // edits that are done, for the game thread
	TFuture<void> Warming; // reads the meshes for Raycast
	TArray<FString> Names;
	TMap<uint64, rs_id> ModelOf; // by visual
	TSet<uint64> Lamps; // models with a light
	TMap<uint64, FQuat> Aims; // of spotlights, in their own frame
	FVector SunDirection = FVector::ZeroVector;
	bool bHasSun = false;
	struct FGlow { rs_glow Look; TArray<FTransform> Where; UMaterialInstanceDynamic* Material = nullptr; };
	TMap<uint64, FGlow> Glows; // by visual; the materials are kept alive by GlowMaterials
	UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> GlowMaterials;
	UPROPERTY() TArray<TObjectPtr<UPointLightComponent>> NightLights;
	FVector NightEye = FVector(1e12);
	double Night = -1;
	TSet<uint64> Grounds;        // visuals that are planes; a click on one selects nothing
	TUniquePtr<FRobosimRunner> Runner;
	TUniquePtr<FRobosimWeather> Weather;
	TUniquePtr<FRobosimMarkers> Markers;
	TUniquePtr<FRobosimSpin> Spin; // propellers
	TUniquePtr<FRobosimLightning> Lightning;
	UPROPERTY() TObjectPtr<class URobosimSound> Sound;
	TUniquePtr<FRobosimParticles> Particles;
	uint64 SceneVersion = 0;
	int64_t SimTime = 0;
	/** Gets the poses of a moment, between two steps of the physics, and sets SimTime. */
	void PosesAt(rs_world* W, int64 Moment);
	/** The poses of the next picture of the film; false when there is none yet. */
	bool NextFilmPoses(rs_world* W);
	bool bFilm = false, bFilmNew = false;
	int64 FilmTick = -1;
	int32 Samples = 1;
	int64 FilmRate = kFilmRate; // frames to a second of the simulation
	bool bSkips = false;
	double PaceBefore = 0;
	double LastTick = 0; // in real time
	int32 LogFrames = 0;
	float LogSeconds = 0, WorstFrame = 0;
	TArray<rs_entity_pose> Poses;
	TMap<rs_id, FTransform> PoseOf;
	TMap<FString, rs_id> SensorOf;
	TMap<FString, rs_id> Models;

	TMap<uint64, FCamera> Cameras;

	/** What sways in the wind, and whether there is any. */
	TArray<TWeakObjectPtr<class UStaticMeshComponent>> Plants;
	bool bPlantsMove = false;
	/** Plants with simpler meshes for the distance, and the components that show them while HoldTrees holds them. */
	struct FGrove
	{
		TWeakObjectPtr<class UInstancedStaticMeshComponent> All;
		uint64 Model = 0;
		TArray<double> From; // cm, from where on the second mesh is meant, the third and so on
		double Gone = 0; // cm, from where on there is none; 0: always one
		TArray<TWeakObjectPtr<class UInstancedStaticMeshComponent>> Held;
	};
	TArray<FGrove> Groves;
	TMap<FString, int32> Heights; // of the trees, metres
	TArray<FVector4> HeldFor;
	int32 GrovesHeld = 0;
	bool bCollects = false;
	double CollectEvery = 0.5; // seconds between two pictures that are kept
	void SetReach(const FGrove& Grove) const;
	enum class EGrowth { None, Leaves, Wood } Growth = EGrowth::None; // of the visual that is built just now
	int32 Tall = 0; // of the same, when it is a plant, metres

	struct FWalker { FString Mesh; uint32 Frames = 0, Wanted = 0, Shown = 0; };
	TMap<uint64, FWalker> Walkers;
	struct FFrame { TFuture<TSharedPtr<struct FMeshDescription>> Making; uint64 Used = 0; };
	TMap<FString, FFrame> ActorFrames; // by the name of their mesh
	UPROPERTY() TMap<FString, TObjectPtr<UStaticMesh>> ActorMeshes; // those that are ready

	UPROPERTY() TArray<TObjectPtr<URobosimCapture>> Captures;
	UPROPERTY() TMap<uint64, TObjectPtr<USceneComponent>> Parts;
	UPROPERTY() TMap<uint64, TObjectPtr<UMaterialInterface>> Solid; // of the visuals that are drawn as glass or wire
	UPROPERTY() TMap<FString, TObjectPtr<UStaticMesh>> Meshes;
	UPROPERTY() TMap<FString, TObjectPtr<UTexture2D>> Textures;
	/** Same look, same material: Unreal then draws equal parts in one go. */
	UPROPERTY() TMap<FString, TObjectPtr<UMaterialInterface>> Materials;
	UPROPERTY() TSet<TObjectPtr<UTexture2D>> Leaves; // colour images with holes
	UPROPERTY() TObjectPtr<UMaterialInterface> SurfaceMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> PaintMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> GlassMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> WaterMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> WireMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> FoliageMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> WoodMaterial; // that sways with its leaves
	UPROPERTY() TObjectPtr<UMaterialInterface> SeasonMaterial; // leaves that open, turn and fall
	UPROPERTY() TObjectPtr<UMaterialInterface> TerrainMaterial;
	/** What machines have reaped or ploughed since the world began. */
	UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> FieldMaterials;
	UPROPERTY() TObjectPtr<UTexture2D> Strips;
	uint64 StripsSeen = 0;
	void ShowStrips(const rs_world* W);
	UPROPERTY() TObjectPtr<UMaterialInterface> GroundMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> GroundMapMaterial;
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> Shapes;
};
