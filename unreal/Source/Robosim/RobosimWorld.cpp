#include "RobosimWorld.h"

#include "Async/Async.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/HierarchicalInstancedStaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "Engine/TextureRenderTarget2D.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RobosimCapture.h"
#include "RobosimSound.h"
#include "MeshDescription.h"
#include "DynamicRHI.h"
#include "RHIStats.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "StaticMeshAttributes.h"
#include "StaticMeshOperations.h"
#include "TextureResource.h"

#if PLATFORM_LINUX
#include <malloc.h>
#endif

namespace
{
	template <typename T, typename F>
	TArray<T> Fetch(F&& Query)
	{
		// The scene can grow between the two calls, so ask until it fits.
		TArray<T> Items;
		for (size_t Count = Query(nullptr, 0); ; )
		{
			Items.SetNumZeroed(Count);
			const size_t Now = Query(Items.GetData(), Count);
			if (Now <= Count) { Items.SetNum(Now); return Items; }
			Count = Now;
		}
	}

	FString Text(const char* S) { return FString(UTF8_TO_TCHAR(S)); }
	void RemovePart(USceneComponent* Part)
	{
		TArray<USceneComponent*> Below; // the tiles of a ground
		Part->GetChildrenComponents(true, Below);
		for (USceneComponent* C : Below) C->DestroyComponent();
		Part->DestroyComponent();
	}

	/** The same chance for all parts of a tree, whichever component draws them: from its place in its model. */
	int32 SeedAt(const FVector& Where, uint64 Model)
	{
		const uint32 Seed = HashCombine(GetTypeHash(Model), HashCombine(GetTypeHash(FMath::RoundToInt32(Where.X)), GetTypeHash(FMath::RoundToInt32(Where.Y))));
		return int32(Seed ? Seed : 1);
	}

	// So many times farther off do the simpler meshes of trees begin where time does not count, in films and in training data: there a change
	// is hard to see. In the window twice as far would cost a quarter of the speed.
	constexpr float FarReach = 8;
	// Small plants and thin trunks, which are left out in the distance, are drawn so many times farther off in a take of a film.
	constexpr double GoneReach = 3;

	constexpr double LargePlane = 20.0; // metres; larger planes are drawn as ground
}

ARobosimWorld::ARobosimWorld()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
}

void ARobosimWorld::BeginPlay()
{
	Super::BeginPlay();
	FString Folder;
	bCollects = FParse::Value(FCommandLine::Get(), TEXT("RobosimDataset="), Folder); // as FRobosimRunner reads it
	FParse::Value(FCommandLine::Get(), TEXT("RobosimDatasetEvery="), CollectEvery);
	FString Kept;
	for (const TCHAR* Films : {TEXT("RobosimVideo="), TEXT("RobosimShots="), TEXT("RobosimPath=")}) if (FParse::Value(FCommandLine::Get(), Films, Kept)) MostFrames = 0;
	if (bCollects) MostFrames = 0;
	FParse::Value(FCommandLine::Get(), TEXT("RobosimFps="), MostFrames);
	PaintMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Paint.M_Paint"));
	GlassMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Glass.M_Glass"));
	WaterMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Water.M_Water"));
	WireMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Wire.M_Wire"));
	SurfaceMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Surface.M_Surface"));
	FoliageMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Foliage.M_Foliage"));
	WoodMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Wood.M_Wood"));
	SeasonMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Season.M_Season"));
	TerrainMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Terrain.M_Terrain"));
	GroundMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Ground.M_Ground"));
	GroundMapMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_GroundMap.M_GroundMap"));
	Shapes = {nullptr}; // by rs_shape
	for (const TCHAR* Name : {TEXT("Cube"), TEXT("Sphere"), TEXT("Cylinder"), TEXT("Plane")})
		Shapes.Add(LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Engine/BasicShapes/%s.%s"), Name, Name)));

	const FString Root = FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT(".."));
	FString Core = Root / TEXT("build/librobosim_core.so");
	ConfigFile = Root / TEXT("config/server.config");
	WorldFile = Root / TEXT("tests/drop.sdf");
	FParse::Value(FCommandLine::Get(), TEXT("RobosimCore="), Core);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimConfig="), ConfigFile);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimWorld="), WorldFile);

	FString Error;
	if (!Api.Load(Core, Error))
	{
		ROBOSIM_LOG(Error, TEXT("Cannot load %s: %s"), *Core, *Error);
		return;
	}
	Api.rs_tell_crashes(getenv("ROBOSIM_CRASH_FILE")); // Unreal's own words follow
	StartWorld();
}

void ARobosimWorld::StartWorld()
{
	Runner = MakeUnique<FRobosimRunner>(Api, WorldFile, ConfigFile);
	// To load a forest takes longer than many a recording: its first seconds would be over before the first picture.
	if (bCollects) Runner->HoldAt = 1;
}

void ARobosimWorld::Clear()
{
	for (URobosimCapture* Capture : Captures) Capture->Finish(); // they still call the core
	if (Sound) Sound->Forget();
	if (Warming.IsValid()) Warming.Wait();
	if (Weather) Weather->Finish();
	for (auto& [Name, Frame] : ActorFrames)
		if (Frame.Making.IsValid()) Frame.Making.Wait();
	Runner.Reset();
	Finished.Empty();
}

void ARobosimWorld::OpenWorld(const FString& File)
{
	if (!Runner) return; // the core itself is missing
	Clear();
	for (URobosimCapture* Capture : Captures) Capture->DestroyComponent();
	for (const auto& [Id, Part] : Parts)
		if (Part) RemovePart(Part);
	Captures.Reset();
	Cameras.Reset();
	Parts.Reset(), Solid.Reset(), Plants.Reset(), Groves.Reset(), Heights.Reset();
	PoseOf.Reset();
	Models.Reset();
	Names.Reset();
	ModelOf.Reset();
	Grounds.Reset();
	Walkers.Reset();
	Glows.Reset();
	GlowMaterials.Reset();
	Markers.Reset();
	Spin.Reset();
	Particles.Reset();
	FieldMaterials.Reset();
	SceneVersion = 0;
	SimTime = 0;
	FilmTick = -1;
	WorldFile = File;
	StartWorld();
}

void ARobosimWorld::Do(FEdit Edit, TFunction<void(const FString&)> Done)
{
	if (!Runner) return;
	Runner->Do([this, Edit = MoveTemp(Edit), Done = MoveTemp(Done)](rs_world* W) mutable
	{
		FString Error = Edit(Api, W);
		Finished.Enqueue([Error = MoveTemp(Error), Done = MoveTemp(Done)]
		{
			if (!Error.IsEmpty()) ROBOSIM_LOG(Warning, TEXT("Edit refused: %s"), *Error);
			if (Done) Done(Error);
		});
	});
}

bool ARobosimWorld::IsPaused() const
{
	rs_world* W = Runner ? Runner->World() : nullptr;
	return W && Api.rs_paused(W);
}

rs_environment ARobosimWorld::GetEnvironment() const
{
	rs_environment Now{};
	if (rs_world* W = Runner ? Runner->World() : nullptr) Api.rs_get_environment(W, &Now);
	return Now;
}

rs_weather ARobosimWorld::GetWeather() const { return GetEnvironment().weather; }

rs_air ARobosimWorld::AirAt(const FVector& Place) const
{
	rs_air Now{};
	const double At[3] = {Place.X / 100, -Place.Y / 100, Place.Z / 100};
	if (rs_world* W = Runner ? Runner->World() : nullptr) Api.rs_air_at(W, At, &Now);
	return Now;
}

bool ARobosimWorld::Tell(const char* What, const FString& Words, FString& Answer) const
{
	rs_world* W = Runner ? Runner->World() : nullptr;
	if (!W) return false;
	char Told[4096] = "";
	const bool bOk = Api.rs_tell(W, What, TCHAR_TO_UTF8(*Words), Told, sizeof Told) == 0;
	Answer = UTF8_TO_TCHAR(Told);
	return bOk;
}

rs_wind ARobosimWorld::GetWind() const
{
	rs_wind Now{};
	if (rs_world* W = Runner ? Runner->World() : nullptr) Api.rs_get_wind(W, &Now);
	return Now;
}

bool ARobosimWorld::Raycast(const FVector& Origin, const FVector& Direction, FHit& Out) const
{
	rs_world* W = Runner ? Runner->World() : nullptr;
	if (!W) return false;
	const double From[3] = {Origin.X / 100, -Origin.Y / 100, Origin.Z / 100};
	const double Along[3] = {Direction.X, -Direction.Y, Direction.Z};
	rs_hit Hit;
	if (!Api.rs_raycast(W, From, Along, 5000, &Hit)) return false;
	const FString* Name = Models.FindKey(Hit.model);
	Out = {Name ? *Name : FString(), RobosimFrames::Position(Hit.point), Grounds.Contains(Hit.visual), Hit.visual};
	return true;
}

FBox ARobosimWorld::ModelBox(const FString& Name) const
{
	FBox Box(ForceInit);
	const rs_id* Id = Models.Find(Name);
	const FTransform* Pose = Id ? PoseOf.Find(*Id) : nullptr;
	if (!Pose) return Box;
	for (const auto& [Visual, Model] : ModelOf)
	{
		if (Model != *Id || Grounds.Contains(Visual)) continue;
		const TObjectPtr<USceneComponent>* Part = Parts.Find(Visual);
		if (const UInstancedStaticMeshComponent* Many = Part ? Cast<UInstancedStaticMeshComponent>(Part->Get()) : nullptr)
			Box += Many->CalcBounds(Many->GetComponentTransform() * Pose->Inverse()).GetBox();
		else if (const UStaticMeshComponent* Mesh = Part ? Cast<UStaticMeshComponent>(Part->Get()) : nullptr)
			Box += Mesh->GetStaticMesh()->GetBoundingBox().TransformBy(Mesh->GetComponentTransform().ToMatrixWithScale() * Pose->ToMatrixNoScale().Inverse());
	}
	return Box;
}

void ARobosimWorld::Dress(const FString& Name, EDress As)
{
	const rs_id* Id = Models.Find(Name);
	if (!Id) return;
	for (const auto& [Visual, Model] : ModelOf)
	{
		const TObjectPtr<USceneComponent>* Found = Model == *Id ? Parts.Find(Visual) : nullptr;
		UMeshComponent* Part = Found ? Cast<UMeshComponent>(Found->Get()) : nullptr;
		if (!Part || !Part->GetNumMaterials() || (As == EDress::Solid && !Solid.Contains(Visual))) continue;
		if (!Solid.Contains(Visual)) Solid.Add(Visual, Part->GetMaterial(0));
		UMaterialInterface* Look = Solid[Visual];
		if (As == EDress::Glass)
		{
			UMaterialInstanceDynamic* Thin = UMaterialInstanceDynamic::Create(GlassMaterial, this);
			FLinearColor Color(0.6f, 0.65f, 0.7f);
			if (const UMaterialInstanceDynamic* Day = Cast<UMaterialInstanceDynamic>(Look)) Day->GetVectorParameterValue(FHashedMaterialParameterInfo(TEXT("BaseColor")), Color);
			Thin->SetVectorParameterValue(TEXT("BaseColor"), Color);
			Thin->SetScalarParameterValue(TEXT("Hidden"), 0.18f);
			Thin->SetScalarParameterValue(TEXT("Roughness"), 0.4f);
			Look = Thin;
		}
		else if (As == EDress::Wire) Look = WireMaterial;
		else Solid.Remove(Visual);
		for (int32 I = 0; I < Part->GetNumMaterials(); ++I) Part->SetMaterial(I, Look);
	}
}

ARobosimWorld::EDress ARobosimWorld::DressOf(const FString& Name) const
{
	const rs_id* Id = Solid.Num() ? Models.Find(Name) : nullptr;
	if (Id)
		for (const auto& [Visual, Was] : Solid)
			if (const rs_id* Model = ModelOf.Find(Visual); Model && *Model == *Id)
			{
				const TObjectPtr<USceneComponent>* Found = Parts.Find(Visual);
				const UMeshComponent* Part = Found ? Cast<UMeshComponent>(Found->Get()) : nullptr;
				return Part && Part->GetMaterial(0) == WireMaterial ? EDress::Wire : EDress::Glass;
			}
	return EDress::Solid;
}

void ARobosimWorld::EndPlay(const EEndPlayReason::Type Reason)
{
	Clear();
	Markers.Reset();
	Spin.Reset();
	Particles.Reset();
	Lightning.Reset();
	Weather.Reset();
	Super::EndPlay(Reason);
}

void ARobosimWorld::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	++LogFrames;
	LogSeconds += DeltaSeconds;
	WorstFrame = FMath::Max(WorstFrame, DeltaSeconds);
	if (LogSeconds >= 5 && Runner)
	{
		ROBOSIM_LOG(Display, TEXT("%.1f fps, worst frame %.1f ms, GPU %.1f ms, real time x%.3f, physics %.3f ms/step"),
			LogFrames / LogSeconds, WorstFrame * 1e3, FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles()),
			Runner->RealTimeFactor(), Runner->StepMilliseconds());
		for (URobosimCapture* Capture : Captures)
			ROBOSIM_LOG(Display, TEXT("  camera %ux%u: %d images so far, %d skipped"), Capture->TextureTarget->SizeX,
				Capture->TextureTarget->SizeY, Capture->NumDelivered(), Capture->NumSkipped());
		LogFrames = 0;
		LogSeconds = WorstFrame = 0;
	}
	rs_world* W = Runner ? Runner->World() : nullptr;
	if (!W) return;
	TFunction<void()> Done;
	while (Finished.Dequeue(Done)) Done();

	if (Api.rs_scene_version(W) != SceneVersion) Rebuild();

	// Never the last step itself: now four and now five of them fall between two pictures, and all that moves would jump.
	const double Real = FPlatformTime::Seconds(), Passed = LastTick > 0 ? Real - LastTick : 0;
	LastTick = Real;
	if (bFilm) bFilmNew = NextFilmPoses(W);
	else if (!Settling) PosesAt(W, Api.rs_next_moment(W, Passed));
	if (Poses.IsEmpty()) Poses = Fetch<rs_entity_pose>([&](rs_entity_pose* Out, size_t N) { return Api.rs_poses(W, Out, N, nullptr); });
	PoseOf.Reset();
	for (const rs_entity_pose& P : Poses)
	{
		const FTransform Pose = RobosimFrames::Pose(P.pose);
		PoseOf.Add(P.id, Pose);
		if (FWalker* Walker = Walkers.Num() ? Walkers.Find(P.id) : nullptr) Walker->Wanted = P.frame;
		if (TObjectPtr<USceneComponent>* Part = Parts.Find(P.id))
		{
			const FQuat* Aim = Aims.Find(P.id);
			(*Part)->SetWorldLocationAndRotation(Pose.GetLocation(), Aim ? Pose.GetRotation() * *Aim : Pose.GetRotation());
			if (Spin) Spin->Turn(P.id, SimTime);
		}
	}
	if (Walkers.Num()) MoveActors();
	if (bHasSun) // the day goes on
	{
		const rs_environment Now = GetEnvironment();
		const FVector Way(Now.sun[0], Now.sun[1], Now.sun[2]);
		if (!Way.IsZero() && FVector::DotProduct(Way, SunDirection.GetSafeNormal()) < 1 - 1e-8) MoveSun(Way);
	}
	if (!Weather) Weather = MakeUnique<FRobosimWeather>(*this, Api);
	const APlayerController* Viewer = GetWorld()->GetFirstPlayerController();
	const FVector Eye = Viewer && Viewer->GetPawn() ? Viewer->GetPawn()->GetActorLocation() : FVector::ZeroVector;
	Weather->PlantsReach = SwayReach() / 100;
	Weather->Tick(W, SceneVersion, Eye, Sun, SimTime);
	// Plants that stand still keep their shadows from picture to picture.
	if (const bool bBlows = Weather->WindSpeed() > 0.05; bBlows != bPlantsMove)
	{
		bPlantsMove = bBlows;
		for (const TWeakObjectPtr<UStaticMeshComponent>& Plant : Plants)
			if (Plant.IsValid()) Plant->SetEvaluateWorldPositionOffset(bBlows);
	}
	if (!Markers) Markers = MakeUnique<FRobosimMarkers>(*this, Api);
	Markers->Tick(W, Eye);
	if (!Particles) Particles = MakeUnique<FRobosimParticles>(*this, Api);
	Particles->Tick(W, Eye);
	ShowStrips(W);
	if (!Lightning) Lightning = MakeUnique<FRobosimLightning>(*this);
	Lightning->Tick(GetEnvironment(), Eye);
	Weather->Flash(Lightning->Shine);
	Relight(false);
	ShineAtNight(Eye);
	if (!Sound) Sound = URobosimSound::Create(*this);
	if (Sound) Sound->Hear(Api, W, Viewer && Viewer->PlayerCameraManager ? FTransform(Viewer->PlayerCameraManager->GetCameraRotation(), Viewer->PlayerCameraManager->GetCameraLocation()) : FTransform(Eye));
	ShootCameras(Eye);
	LimitFrames();
}

void ARobosimWorld::LimitFrames() const
{
	double Most = bFilm ? 0 : FMath::Max(MostFrames, 0);
	// A picture of a camera is as late as the window's next one: twice as many as the fastest camera takes keep it on time, also when the world runs fast.
	if (Most > 0)
		for (const auto& [Id, Camera] : Cameras)
			if (Camera.LastShot >= 0 && SimTime - Camera.LastShot < 1'000'000'000)
				Most = Camera.Spec.update_rate > 0 ? FMath::Max(Most, 2 * Camera.Spec.update_rate * FMath::Max(1.0, Runner->RealTimeFactor())) : 1000;
	if (GEngine && FMath::Abs(GEngine->GetMaxFPS() - Most) > 0.5) GEngine->SetMaxFPS(Most);
}

void ARobosimWorld::StartFilm(int32 InSamples, int32 Slow)
{
	bFilm = true;
	for (const TWeakObjectPtr<UStaticMeshComponent>& Plant : Plants)
		if (Plant.IsValid()) Plant->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Auto, Plant->SetWorldPositionOffsetDisableDistance(SwayReach()), Plant->MarkRenderStateDirty();
	for (const FGrove& Grove : Groves) SetReach(Grove);
	Samples = InSamples;
	FilmRate = int64(kFilmRate) * Slow;
	URobosimCapture::bPatient = true;
	FApp::SetUseFixedTimeStep(true);
	FApp::SetFixedDeltaTime(1.0 / (FilmRate * Samples));
}

void ARobosimWorld::SetReach(const FGrove& Grove) const
{
	UInstancedStaticMeshComponent* All = Grove.All.Get();
	if (!All) return;
	const float Reach = bFilm || bCollects ? FarReach : 1;
	All->SetLODDistanceScale(Reach);
	if (Grove.Gone > 0) All->SetCullDistances(int32(Grove.Gone * Reach * 0.9), int32(Grove.Gone * Reach));
}

void ARobosimWorld::Collect(bool bNow)
{
	bCollects = bNow;
	if (!bFilm && Runner) Settling = 0, Runner->HoldAt = MAX_int64;
	for (const TWeakObjectPtr<UStaticMeshComponent>& Plant : Plants)
		if (Plant.IsValid()) Plant->SetWorldPositionOffsetDisableDistance(SwayReach());
	for (const FGrove& Grove : Groves) SetReach(Grove);
}

void ARobosimWorld::HoldTrees(const TArray<FVector4>& Way)
{
	if (Way == HeldFor && GrovesHeld == Groves.Num()) return;
	const double Began = FPlatformTime::Seconds();
	Groves.RemoveAll([](const FGrove& Grove) { return !Grove.All.IsValid(); });
	Plants.RemoveAll([](const TWeakObjectPtr<UStaticMeshComponent>& Plant) { return !Plant.IsValid(); });
	HeldFor = Way;
	GrovesHeld = Groves.Num();
	TArray<int32> Count;
	Count.SetNumZeroed(MAX_STATIC_MESH_LODS + 1);
	for (FGrove& Grove : Groves)
	{
		UInstancedStaticMeshComponent* All = Grove.All.Get();
		for (const TWeakObjectPtr<UInstancedStaticMeshComponent>& Old : Grove.Held)
			if (Old.IsValid()) Plants.Remove(Old.Get()), Old->DestroyComponent();
		Grove.Held.Reset();
		All->SetVisibility(Way.IsEmpty());
		if (Way.IsEmpty()) continue;

		struct FShare { TArray<FTransform> Where; TArray<FInstancedStaticMeshRandomSeed> Seeds; };
		TArray<FShare> Shares;
		Shares.SetNum(Grove.From.Num() + 1);
		const FTransform Place = All->GetComponentTransform();
		const FVector Middle = All->GetStaticMesh()->GetBounds().Origin;
		for (int32 I = 0; I < All->GetInstanceCount(); ++I)
		{
			FTransform Tree;
			All->GetInstanceTransform(I, Tree);
			const FVector At = Place.TransformPosition(Tree.TransformPosition(Middle));
			double Near = MAX_dbl;
			for (int32 K = 0; K < Way.Num(); ++K)
			{
				const FVector4 &A = Way[K], &B = Way[FMath::Min(K + 1, Way.Num() - 1)];
				Near = FMath::Min(Near, FMath::PointDistToSegment(At, FVector(A), FVector(B)) / FMath::Max(A.W, B.W));
			}
			Near /= Tree.GetMaximumAxisScale();
			if (Grove.Gone > 0 && Near > GoneReach * Grove.Gone) { ++Count.Last(); continue; }
			int32 Level = 0;
			while (Level < Grove.From.Num() && Near >= FarReach * Grove.From[Level]) ++Level;
			++Count[Level];
			Shares[Level].Seeds.Add({Shares[Level].Where.Num(), SeedAt(Tree.GetLocation() * All->GetComponentScale(), Grove.Model)});
			Shares[Level].Where.Add(Tree);
		}
		for (int32 Level = 0; Level < Shares.Num(); ++Level)
		{
			if (Shares[Level].Where.IsEmpty()) continue;
			UInstancedStaticMeshComponent* Some = NewObject<UInstancedStaticMeshComponent>(this);
			Some->SetMobility(EComponentMobility::Movable);
			Some->SetupAttachment(All); // and goes with it
			Some->SetStaticMesh(All->GetStaticMesh());
			for (int32 I = 0; I < All->GetNumMaterials(); ++I) Some->SetMaterial(I, All->GetMaterial(I));
			Some->SetCastShadow(All->CastShadow);
			Some->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			Some->ForcedLodModel = Level + 1;
			Some->AdditionalRandomSeeds = MoveTemp(Shares[Level].Seeds);
			Some->AddInstances(Shares[Level].Where, false);
			Some->SetWorldPositionOffsetDisableDistance(All->WorldPositionOffsetDisableDistance);
			Some->SetEvaluateWorldPositionOffset(bPlantsMove);
			Some->SetBoundsScale(All->BoundsScale);
			Some->ShadowCacheInvalidationBehavior = All->ShadowCacheInvalidationBehavior;
			Some->RegisterComponent();
			Grove.Held.Add(Some);
			Plants.Add(Some);
		}
	}
	if (Way.IsEmpty() || Groves.IsEmpty()) return;
	FString Said;
	for (int32 I = 0; I < 8; ++I) Said += FString::Printf(TEXT(" %d"), Count[I]);
	ROBOSIM_LOG(Display, TEXT("Trees keep their meshes in this take: parts by mesh%s, %d too far, %.2f s"), *Said, Count.Last(), FPlatformTime::Seconds() - Began);
}

void ARobosimWorld::SkipFilmTo(double Seconds, double Pace)
{
	const int64 Next = FMath::Max(FilmTick / Samples + 1, FMath::CeilToInt64(Seconds * FilmRate)) * Samples;
	if (!bSkips) PaceBefore = Runner->Pace;
	bSkips = true;
	Runner->Pace = Pace;
	FilmTick = Next - 1;
	Runner->HoldAt = FilmTime(Next);
}

void ARobosimWorld::PosesAt(rs_world* W, int64 Moment)
{
	Poses = Fetch<rs_entity_pose>([&](rs_entity_pose* Out, size_t N) { return Api.rs_poses_at(W, Moment, Out, N, &SimTime); });
}

bool ARobosimWorld::NextFilmPoses(rs_world* W)
{
	if (FilmTick < 0) // the world has just opened
	{
		FilmTick = Api.rs_sim_time_ns(W) / 1'000'000'000 * FilmRate * Samples + Samples - 1;
		Runner->HoldAt = FilmTime(FilmTick + 1);
	}
	const int64 Time = FilmTime(FilmTick + 1);
	// A paused world never comes there; the window has to live on.
	const double GiveUp = FPlatformTime::Seconds() + 0.05;
	while (!(Runner->IsHeld() && Api.rs_sim_time_ns(W) >= Time))
	{
		if (FPlatformTime::Seconds() > GiveUp) return false;
		FPlatformProcess::SleepNoStats(0.0001f);
	}
	if (bSkips) bSkips = false, Runner->Pace = PaceBefore;
	PosesAt(W, Time);
	SimTime = Time;
	++FilmTick;
	const int64 Next = FilmTime(FilmTick + 1);
	Runner->HoldAt = Next; // the physics goes on while this picture is drawn
	FApp::SetFixedDeltaTime((Next - Time) * 1e-9);
	return true;
}

void ARobosimWorld::ShineAtNight(const FVector& Eye)
{
	if (Glows.IsEmpty() || !bHasSun) return;
	// Lamps go on when the sun is about to set, windows with them.
	const double Now = FMath::SmoothStep(-0.05, 0.05, SunDirection.GetSafeNormal().Z);
	const bool bChanged = !FMath::IsNearlyEqual(Now, Night, 0.002);
	if (bChanged)
	{
		Night = Now;
		for (auto& [Id, G] : Glows)
			if (G.Material) G.Material->SetScalarParameterValue(TEXT("Night"), float(Night));
	}
	if (!bChanged && FVector::DistSquared(Eye, NightEye) < FMath::Square(300.0)) return;
	NightEye = Eye;
	// Only the nearest copies get a light of their own: a city has thousands. Cameras on robots see by them, too.
	constexpr int32 kLights = 64, kShadows = 6;
	constexpr double Reach = 25000; // cm
	TArray<FVector, TInlineAllocator<8>> Eyes = {Eye};
	for (const auto& [Id, Camera] : Cameras)
		if (Camera.Captures.Num() && Eyes.Num() < 8) Eyes.Add(Camera.Captures[0]->GetComponentLocation());
	struct FSpot { double Far; FVector At; const rs_glow* Look; };
	TArray<FSpot> Spots;
	if (Night > 0)
		for (const auto& [Id, G] : Glows)
		{
			if (G.Look.candela <= 0) continue;
			const TObjectPtr<USceneComponent>* Part = Parts.Find(Id);
			if (!Part || !*Part) continue;
			const FTransform Frame = (*Part)->GetComponentTransform();
			const FVector In = FVector(G.Look.at[0], -G.Look.at[1], G.Look.at[2]) * 100;
			for (const FTransform& Copy : G.Where)
			{
				const FVector At = Frame.TransformPosition(Copy.TransformPosition(In));
				double Far = MAX_dbl;
				for (const FVector& From : Eyes) Far = FMath::Min(Far, FVector::Dist(From, At));
				if (Far < Reach) Spots.Add({Far, At, &G.Look});
			}
		}
	Spots.Sort([](const FSpot& A, const FSpot& B) { return A.Far < B.Far; });
	for (int32 I = 0; I < FMath::Max(NightLights.Num(), FMath::Min(Spots.Num(), kLights)); ++I)
	{
		if (!NightLights.IsValidIndex(I))
		{
			UPointLightComponent* New = NewObject<UPointLightComponent>(this);
			New->SetMobility(EComponentMobility::Movable);
			New->SetupAttachment(RootComponent);
			New->RegisterComponent();
			New->SetIntensityUnits(ELightUnits::Candelas);
			New->SetSourceRadius(12);
			NightLights.Add(New);
		}
		UPointLightComponent* Light = NightLights[I];
		const bool bOn = I < FMath::Min(Spots.Num(), kLights);
		Light->SetVisibility(bOn);
		if (!bOn) continue;
		const FSpot& S = Spots[I];
		Light->SetWorldLocation(S.At);
		Light->SetLightColor(FLinearColor(S.Look->color[0], S.Look->color[1], S.Look->color[2]));
		Light->SetAttenuationRadius(S.Look->range * 100);
		Light->SetCastShadows(I < kShadows);
		// The last ones fade, so that none goes on or off in sight.
		Light->SetIntensity(float(S.Look->candela * Night * FMath::Clamp((Reach - S.Far) / 5000, 0.0, 1.0)));
	}
}

void ARobosimWorld::ShootCameras(const FVector& Eye)
{
	rs_world* W = Runner->World();
	bool bLooked = false;
	// Leaves and twigs are smaller than a pixel, so one picture of a wood is full of dots, and where it moves the pictures before do not help.
	// For training data the world stands still until each picture has come to rest.
	const bool bSettles = Settling > 0, bStands = bSettles || (bCollects && !bFilm && Plants.Num() > 0);
	if (bSettles) --Settling;
	bool bBegins = false;
	for (auto& [Id, Camera] : Cameras)
	{
		for (URobosimCapture* Capture : Camera.Captures) Capture->Collect();
		if (bSettles)
		{
			if (Camera.Waking == 0) continue;
			Camera.Waking = Settling;
			Weather->LookFrom(W, Camera.LastPlace, Camera.Speed);
			bLooked = true;
			for (URobosimCapture* Capture : Camera.Captures) Capture->Shoot(SimTime, Settling, true);
			continue;
		}
		// The first poses at or after each due time are drawn, and stamped as such.
		const double Period = Camera.Spec.update_rate > 0 ? 1e9 / Camera.Spec.update_rate : 1;
		const bool bRewound = SimTime < Camera.LastShot;
		// The moments of a film are cut to whole nanoseconds: 60 a second and a camera with 60 Hz are to meet each time.
		const auto Due = [Period](int64 Time) { return FMath::FloorToInt64((Time + 1000) / Period); };
		if (!bRewound && Camera.LastShot >= 0 && Due(SimTime) <= Due(Camera.LastShot))
			continue;
		if (!Api.rs_camera_wanted(W, Id)) continue;
		if (Camera.Captures.Num())
		{
			const FVector Place = Camera.Captures[0]->GetComponentLocation();
			Camera.Speed = SimTime > Camera.LastShot && Camera.LastShot >= 0 ? (Place - Camera.LastPlace) / 100 / ((SimTime - Camera.LastShot) * 1e-9) : FVector::ZeroVector;
			Weather->LookFrom(W, Place, Camera.Speed);
			Weather->Watched = Place, Weather->WatchedAt = SimTime;
			Camera.LastPlace = Place;
			bLooked = true;
		}
		if (rs_camera Spec; Api.rs_get_camera(W, Id, &Spec) == 0 && (Spec.version != Camera.Spec.version || Camera.Bias != Weather->Bias()))
		{
			const rs_camera& Old = Camera.Spec;
			const bool bOther = Spec.width != Old.width || Spec.height != Old.height || Spec.side_count != Old.side_count || Spec.near_clip != Old.near_clip ||
				Spec.far_clip != Old.far_clip || FMemory::Memcmp(Spec.sides, Old.sides, sizeof Spec.sides) != 0;
			Camera.Spec = Spec;
			Camera.Bias = Weather->Bias();
			if (bOther)
			{
				RemoveCaptures(Camera);
				AddCaptures(Camera, Parts.FindRef(Id));
			}
			for (URobosimCapture* Capture : Camera.Captures) Capture->Follow(Spec, Camera.Bias);
		}
		if (bStands)
		{
			bBegins = true;
			Camera.Waking = URobosimCapture::kWaking;
			for (URobosimCapture* Capture : Camera.Captures) Capture->Shoot(SimTime, Camera.Waking, true);
			Camera.LastShot = SimTime;
			continue;
		}
		if (Camera.Waking == 0 && (Camera.LastShot < 0 || bRewound || SimTime - Camera.LastShot > FMath::Max(1e9, 2 * Period))) Camera.Waking = URobosimCapture::kWaking + 1;
		if (Camera.Waking > 0) --Camera.Waking;
		for (URobosimCapture* Capture : Camera.Captures) Capture->Shoot(SimTime, Camera.Waking);
		if (Camera.Waking == 0) Camera.LastShot = SimTime;
	}
	if (bBegins) Settling = URobosimCapture::kWaking, Runner->HoldAt = 0;
	else if (bStands && Settling == 0 && SimTime >= Runner->HoldAt)
	{
		// On to the next moment that is to be kept, and no farther, however long the pictures took.
		double Period = 1;
		for (const auto& [Id, Camera] : Cameras) Period = FMath::Min(Period, Camera.Spec.update_rate > 0 ? 1 / Camera.Spec.update_rate : 0.0);
		const int64 Every = FMath::Max(int64(FMath::Max(Period, CollectEvery) * 1e9), int64(1'000'000));
		Runner->HoldAt = (SimTime / Every + 1) * Every;
	}
	else if (!bFilm && !bStands && Runner->HoldAt != MAX_int64) Runner->HoldAt = MAX_int64;
	if (bLooked) Weather->LookFrom(W, Eye, Weather->Eye()); // the window comes last
}

void ARobosimWorld::RemoveCaptures(FCamera& Camera)
{
	for (URobosimCapture* Capture : Camera.Captures)
	{
		Capture->Finish();
		Captures.Remove(Capture);
		Capture->DestroyComponent();
	}
	Camera.Captures.Reset();
}

void ARobosimWorld::AddCaptures(FCamera& Camera, USceneComponent* Mount)
{
	rs_world* W = Runner->World();
	const rs_camera& C = Camera.Spec;
	Camera.Bias = 1e9f;
	const TSharedPtr<FRobosimExposure, ESPMode::ThreadSafe> Exposure = MakeShared<FRobosimExposure, ESPMode::ThreadSafe>();
	for (uint32 Side = 0; Side < C.side_count; ++Side)
	{
		URobosimCapture* Capture = NewObject<URobosimCapture>(this);
		Capture->SetupImage(C.width, C.height, C.horizontal_fov, C.near_clip, C.far_clip, false, [this, W, Id = C.id, Side](int64 Time, TArray<uint8>&& Pixels)
		{
			char Err[256] = "";
			if (Api.rs_publish_side(W, Id, Side, Time, Pixels.GetData(), Pixels.Num(), Err, sizeof Err))
				ROBOSIM_LOG(Warning, TEXT("Image not published: %s"), UTF8_TO_TCHAR(Err));
		});
		Capture->ShareExposure(Exposure);
		Capture->SetupAttachment(Mount);
		Capture->SetRelativeRotation(RobosimFrames::Rotation(C.sides[Side]));
		Capture->RegisterComponent();
		Captures.Add(Capture);
		Camera.Captures.Add(Capture);
	}
	for (const bool bDepth : {false, true})
	{
		if (C.side_count || !(bDepth ? C.depth : C.color)) continue;
		URobosimCapture* Capture = NewObject<URobosimCapture>(this);
		Capture->SetupImage(C.width, C.height, C.horizontal_fov, bDepth ? C.depth_near : C.near_clip,
			bDepth ? C.depth_far : C.far_clip, bDepth, [this, W, Id = C.id, bDepth](int64 Time, TArray<uint8>&& Pixels)
			{
				char Err[256] = "";
				if (Api.rs_publish_image(W, Id, bDepth ? RS_IMAGE_DEPTH32F : RS_IMAGE_RGB8, Time, Pixels.GetData(), Pixels.Num(), Err, sizeof Err))
					ROBOSIM_LOG(Warning, TEXT("Image not published: %s"), UTF8_TO_TCHAR(Err));
			});
		Capture->SetupAttachment(Mount);
		Capture->RegisterComponent();
		Captures.Add(Capture);
		Camera.Captures.Add(Capture);
	}
}

void ARobosimWorld::BuildCameras()
{
	rs_world* W = Runner->World();
	TSet<uint64> Alive;
	for (const rs_camera& C : Fetch<rs_camera>([&](rs_camera* Out, size_t N) { return Api.rs_cameras(W, Out, N); }))
	{
		Alive.Add(C.id);
		if (Cameras.Contains(C.id)) continue;
		USceneComponent* Mount = NewObject<USceneComponent>(this);
		Mount->SetMobility(EComponentMobility::Movable);
		Mount->SetupAttachment(RootComponent);
		Mount->RegisterComponent();
		Parts.Add(C.id, Mount);
		FCamera& Camera = Cameras.Add(C.id);
		Camera.Spec = C;
		AddCaptures(Camera, Mount);
		ROBOSIM_LOG(Display, TEXT("Camera %ux%u at %.0f Hz on %s"), C.width, C.height, C.update_rate, UTF8_TO_TCHAR(C.topic));
	}
	for (auto It = Cameras.CreateIterator(); It; ++It)
	{
		if (Alive.Contains(It.Key())) continue;
		RemoveCaptures(It.Value());
		It.RemoveCurrent();
	}
}

bool ARobosimWorld::FindModel(const FString& Name, FTransform& Out) const
{
	const rs_id* Id = Models.Find(Name);
	const FTransform* Pose = Id ? PoseOf.Find(*Id) : nullptr;
	if (Pose) Out = *Pose;
	return Pose != nullptr;
}

void ARobosimWorld::Rebuild()
{
	rs_world* W = Runner->World();
	SceneVersion = Api.rs_scene_version(W);

	Models.Reset();
	Names.Reset();
	ModelOf.Reset();
	Lamps.Reset();
	bHasSun = false;
	Grounds.Reset();
	const TArray<rs_entity> Entities = Fetch<rs_entity>([&](rs_entity* Out, size_t N) { return Api.rs_entities(W, Out, N); });
	TMap<rs_id, rs_id> ParentOf;
	for (const rs_entity& E : Entities)
	{
		ParentOf.Add(E.id, E.parent);
		if (E.kind == RS_MODEL && E.parent == 0) Models.Add(Text(E.name), E.id);
	}
	Models.GetKeys(Names);
	Names.Sort();
	SensorOf.Reset();
	TMap<rs_id, FString> NameOf;
	for (const auto& [Name, Id] : Models) NameOf.Add(Id, Name);
	for (const rs_entity& E : Entities)
	{
		if (E.kind != RS_SENSOR) continue;
		rs_id Top = E.id;
		while (const rs_id* Up = ParentOf.Find(Top)) { if (!*Up) break; Top = *Up; }
		if (const FString* Of = NameOf.Find(Top)) SensorOf.FindOrAdd(*Of + TEXT("/") + Text(E.name), E.id);
	}
	for (const rs_entity& E : Entities)
	{
		if (E.kind != RS_VISUAL && E.kind != RS_LIGHT) continue;
		rs_id Top = E.id;
		while (const rs_id* Parent = ParentOf.Find(Top))
		{
			if (*Parent == 0) break;
			Top = *Parent;
		}
		if (E.kind == RS_LIGHT) Lamps.Add(Top);
		else ModelOf.Add(E.id, Top);
	}

	// Ids are never reused, so what is already drawn can stay.
	TSet<uint64> Alive;
	for (const rs_visual& V : Fetch<rs_visual>([&](rs_visual* Out, size_t N) { return Api.rs_visuals(W, Out, N); }))
	{
		Alive.Add(V.id);
		if (V.shape == RS_SHAPE_PLANE || V.shape == RS_SHAPE_HEIGHTMAP) Grounds.Add(V.id);
		if (Parts.Contains(V.id)) continue;
		if (V.shape == RS_SHAPE_HEIGHTMAP)
		{
			if (USceneComponent* Ground = BuildTerrain(V)) Parts.Add(V.id, Ground);
		}
		else if (UStaticMeshComponent* Part = BuildVisual(V)) Parts.Add(V.id, Part);
	}
	BuildLights();
	for (const rs_light& L : Fetch<rs_light>([&](rs_light* Out, size_t N) { return Api.rs_lights(W, Out, N); }))
		Alive.Add(L.id);
	BuildCameras();
	for (const auto& [Id, Camera] : Cameras) Alive.Add(Id);
	for (auto It = Parts.CreateIterator(); It; ++It)
	{
		if (Alive.Contains(It.Key())) continue;
		if (It.Value()) RemovePart(It.Value());
		Walkers.Remove(It.Key());
		if (Spin) Spin->Forget(It.Key());
		Glows.Remove(It.Key());
		It.RemoveCurrent();
	}
	// The first ray after a change reads meshes; not on this thread.
	if (Warming.IsValid()) Warming.Wait();
	// Without a window nobody points at anything: films and training data save the time and, for a forest, a gigabyte.
	if (!FParse::Param(FCommandLine::Get(), TEXT("RenderOffscreen"))) Warming = Async(EAsyncExecution::ThreadPool, [this, W]
	{
		const double From[3] = {0, 0, 0}, Up[3] = {0, 0, 1};
		Api.rs_raycast(W, From, Up, 1, nullptr);
	});
	ROBOSIM_LOG(Display, TEXT("Scene %llu: %d models, %d parts, %d meshes, %d cameras"),
		SceneVersion, Models.Num(), Parts.Num(), Meshes.Num(), Cameras.Num());
	// What reading the files took goes back to the system: for a forest that is much.
	const uint64 Before = FPlatformMemory::GetStats().UsedPhysical;
	FMemory::Trim(true);
#if PLATFORM_LINUX
	malloc_trim(0);
#endif
	ROBOSIM_LOG(Display, TEXT("Memory: %.1f GiB, %.1f before the files were let go"), FPlatformMemory::GetStats().UsedPhysical / 1073741824.0, Before / 1073741824.0);
}

void ARobosimWorld::Relight(bool bStart)
{
	static const TArray<IConsoleVariable*> All = {IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.RadianceCache.ForceFullUpdate")),
		IConsoleManager::Get().FindConsoleVariable(TEXT("r.LumenScene.Lighting.ForceLightingUpdate"))};
	if (bStart) Relighting = 40;    // pictures; the sky, too, is taken anew in parts
	else if (Relighting == 0 || --Relighting > 0) return;
	for (IConsoleVariable* One : All)
		if (One) One->Set(bStart ? 1 : 0, ECVF_SetByCode);
}

void ARobosimWorld::MoveSun(const FVector& Way)
{
	// What Lumen remembers of the light in the air fades over seconds. After a leap of the sun, as when a world opens at night, that is wrong light.
	if (FVector::DotProduct(Way.GetSafeNormal(), SunDirection.GetSafeNormal()) < 0.99) Relight(true);
	SunDirection = Way;
	if (!Sun) return;
	Sun->SetWorldRotation(FVector(Way.X, -Way.Y, Way.Z).Rotation());
	if (Moon) Moon->SetVisibility(Way.Z > 0.07);
	Sun->SetVisibility(Way.Z < 0.1); // six degrees down, its last light is gone
}

void ARobosimWorld::BuildLights()
{
	rs_world* W = Runner->World();
	for (const rs_light& L : Fetch<rs_light>([&](rs_light* Out, size_t N) { return Api.rs_lights(W, Out, N); }))
	{
		// The level's own sun stands in for directional lights: SDF gives no
		// physical unit, and the sky needs exactly one sun.
		if (!L.on || Parts.Contains(L.id)) continue;
		if (L.type == RS_LIGHT_DIRECTIONAL)
		{
			// `Poses` is still of the last frame here, so ask again.
			for (const rs_entity_pose& P : Fetch<rs_entity_pose>([&](rs_entity_pose* Out, size_t N) { return Api.rs_poses(W, Out, N, nullptr); }))
				if (P.id == L.id && Sun && !bHasSun)
				{
					const FVector Way = RobosimFrames::Rotation(P.pose.q).RotateVector(RobosimFrames::Direction(L.direction));
					bHasSun = true;
					MoveSun(FVector(Way.X, -Way.Y, Way.Z));
				}
			continue;
		}
		UPointLightComponent* Light = L.type == RS_LIGHT_SPOT
			? NewObject<USpotLightComponent>(this) : NewObject<UPointLightComponent>(this);
		Light->SetMobility(EComponentMobility::Movable);
		Light->SetupAttachment(RootComponent);
		Light->RegisterComponent();
		Light->SetIntensityUnits(ELightUnits::Candelas);
		Light->SetIntensity(L.intensity * 100.f);
		Light->SetLightColor(FLinearColor(L.diffuse[0], L.diffuse[1], L.diffuse[2]));
		Light->SetAttenuationRadius(L.range * 100.0);
		Light->SetCastShadows(L.cast_shadows != 0);
		if (USpotLightComponent* Spot = Cast<USpotLightComponent>(Light))
		{
			Spot->SetInnerConeAngle(FMath::RadiansToDegrees(L.inner_angle) / 2);
			Spot->SetOuterConeAngle(FMath::RadiansToDegrees(L.outer_angle) / 2);
			// Unreal's shine along x, SDF's along a direction of their own.
			Aims.Add(L.id, FQuat::FindBetweenNormals(FVector::XAxisVector, RobosimFrames::Direction(L.direction)));
		}
		Parts.Add(L.id, Light);
	}
}

UStaticMeshComponent* ARobosimWorld::BuildVisual(const rs_visual& V)
{
	bStill = V.still != 0;
	Hidden = 0;
	Finish = V.shape == RS_SHAPE_MESH ? Api.rs_mesh_finish(V.mesh, &Hidden) : RS_FINISH_PLAIN;
	if (Finish == RS_FINISH_WATER && !Api.rs_mesh_water(V.mesh, &Water))
	{
		ROBOSIM_LOG(Warning, TEXT("%s.finish: this is no description of water"), *Text(V.mesh));
		Finish = RS_FINISH_PLAIN;
	}
	UStaticMesh* Mesh = nullptr;
	FVector Scale = FVector::OneVector;
	const TArray<rs_instance> Copies = V.shape != RS_SHAPE_MESH ? TArray<rs_instance>()
		: Fetch<rs_instance>([&](rs_instance* Out, size_t N) { return Api.rs_mesh_instances(V.mesh, Out, N); });
	// Of the things that stand in many copies, those with holes in their images are plants; these are the trunks of trees, see scripts/assets/trees.py.
	const FString File = V.shape == RS_SHAPE_MESH ? Text(V.mesh) : FString();
	Growth = Copies.IsEmpty() ? EGrowth::None : File.EndsWith(TEXT("_stem.obj")) || File.EndsWith(TEXT("_upper.obj")) ? EGrowth::Wood : EGrowth::Leaves;
	switch (V.shape)
	{
	case RS_SHAPE_BOX: Scale = FVector(V.size[0], V.size[1], V.size[2]); break;
	case RS_SHAPE_SPHERE: Scale = FVector(V.size[0] * 2); break;
	case RS_SHAPE_CYLINDER: Scale = FVector(V.size[0] * 2, V.size[0] * 2, V.size[1]); break;
	case RS_SHAPE_PLANE: Scale = FVector(V.size[0], V.size[1], 1); break;
	case RS_SHAPE_MESH: Scale = FVector(V.size[0], V.size[1], V.size[2]); Mesh = V.frames ? ActorFrame(Text(V.mesh), 0) : LoadMesh(V); break;
	default: return nullptr;
	}
	if (V.frames) Walkers.Add(V.id, {Text(V.mesh), V.frames});
	if (V.shape != RS_SHAPE_MESH) Mesh = Shapes[V.shape];
	if (!Mesh) return nullptr;
	Tall = 0;
	if (Growth != EGrowth::None)
	{
		// How high the tree is, in whole metres: by that it swings. Its wood and its leaves, X_stem.obj and X_crown.obj, must get the same number.
		// It belongs to the material and is not read for each copy at each corner, which costs speed.
		FString Tree = File;
		if (int32 At; Tree.FindLastChar(TEXT('_'), At)) Tree.LeftInline(At);
		Tall = Heights.FindOrAdd(Tree, FMath::Max(FMath::RoundToInt32(Mesh->GetBoundingBox().Max.Z * Scale.Z / 100), 1));
	}

	// Copies with simpler meshes for the distance go over into them pixel by pixel: only the hierarchical kind can do that. The others would change at once.
	const bool bLevels = Growth != EGrowth::None && Mesh->GetNumLODs() > 1;
	UInstancedStaticMeshComponent* Many = Copies.IsEmpty() ? nullptr
		: bLevels ? NewObject<UHierarchicalInstancedStaticMeshComponent>(this) : NewObject<UInstancedStaticMeshComponent>(this);
	UStaticMeshComponent* Part = Many ? Many : NewObject<UStaticMeshComponent>(this);
	Part->SetMobility(EComponentMobility::Movable);
	Part->SetupAttachment(RootComponent);
	Part->SetStaticMesh(Mesh);
	Part->SetWorldScale3D(Scale);
	Part->SetCastShadow(V.cast_shadows != 0);
	Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	if (V.shape == RS_SHAPE_PLANE && FMath::Min(V.size[0], V.size[1]) >= LargePlane)
	{
		// Planes are endless in the physics, so the ground reaches the horizon.
		Part->SetWorldScale3D(FVector(FMath::Max(V.size[0], 20000.0), FMath::Max(V.size[1], 20000.0), 1));
		Part->SetMaterial(0, V.has_material && V.albedo_map[0]
			? MakeMaterial(V.diffuse, 0, V.roughness, V.albedo_map, V.normal_map, V.roughness_map, "", true) : GroundMaterial.Get());
	}
	else if (V.has_material || V.shape != RS_SHAPE_MESH)
	{
		static const float Grey[4] = {0.7f, 0.7f, 0.7f, 1.f};
		UMaterialInterface* Material = V.has_material
			? MakeMaterial(V.diffuse, V.metallic, V.roughness, V.albedo_map, V.normal_map, V.roughness_map, V.metalness_map)
			: MakeMaterial(Grey, 0, 0.6f, "");
		for (int32 I = 0; I < Mesh->GetStaticMaterials().Num(); ++I) Part->SetMaterial(I, Material);
	}
	if (Many)
	{
		Many->NumCustomDataFloats = Finish == RS_FINISH_PAINT ? 3 : 0;
		TArray<FTransform> Where;
		Where.Reserve(Copies.Num());
		for (const rs_instance& I : Copies)
			Where.Emplace(FRotator(0, -FMath::RadiansToDegrees(I.yaw), 0), FVector(I.x, -I.y, I.z) * 100 / Scale, FVector(I.scale));
		if (Growth != EGrowth::None)
			for (int32 I = 0; I < Where.Num(); ++I) Many->AdditionalRandomSeeds.Add({I, SeedAt(Where[I].GetLocation() * Scale, ModelOf.FindRef(V.id))});
		Many->AddInstances(Where, false);
		if (Finish == RS_FINISH_PAINT)
			for (int32 I = 0; I < Copies.Num(); ++I) Many->SetCustomData(I, MakeArrayView(Copies[I].color, 3), I + 1 == Copies.Num());
		// Grass and stones too small to be seen are left out in the distance.
		const float Radius = Mesh->GetBounds().SphereRadius * Scale.GetMax();
		if (Radius < 150) Many->SetCullDistances(Radius * 250, Radius * 350);
		FGrove Grove;
		// LoadMesh reckons with half the diagonal of the box, Unreal with the sphere around the mesh: it changes so much nearer.
		const double Round = Mesh->GetBounds().SphereRadius / Mesh->GetBounds().BoxExtent.Length();
		for (const rs_mesh_level& L : Fetch<rs_mesh_level>([&](rs_mesh_level* Out, size_t N) { return Api.rs_mesh_levels(V.mesh, Out, N); }))
			if (*L.mesh) Grove.From.Add(L.distance * 100 * Round);
			else Grove.Gone = L.distance * 100;
		if (bLevels)
		{
			Grove.From.SetNum(FMath::Min(Grove.From.Num(), Mesh->GetNumLODs() - 1));
			Grove.All = Many;
			Grove.Model = ModelOf.FindRef(V.id);
			SetReach(Grove);
			Groves.Add(MoveTemp(Grove));
		}
		else if (Grove.Gone > 0) Many->SetCullDistances(int32(Grove.Gone * 0.9), int32(Grove.Gone));
	}
	if (rs_glow Look; V.shape == RS_SHAPE_MESH && Api.rs_mesh_glow(V.mesh, &Look))
	{
		// A material of its own: the usual ones are shared by all that look the same by day.
		FGlow& G = Glows.Add(V.id);
		G.Look = Look;
		if (Many) for (const rs_instance& I : Copies) G.Where.Emplace(FRotator(0, -FMath::RadiansToDegrees(I.yaw), 0), FVector(I.x, -I.y, I.z) * 100 / Scale, FVector(I.scale));
		else G.Where.Add(FTransform::Identity);
		if (UMaterialInstanceDynamic* Own = UMaterialInstanceDynamic::Create(SurfaceMaterial, this))
		{
			if (UMaterialInstanceDynamic* Day = Cast<UMaterialInstanceDynamic>(Part->GetMaterial(0))) Own->CopyParameterOverrides(Day);
			Own->SetVectorParameterValue(TEXT("Glow"), FLinearColor(Look.color[0], Look.color[1], Look.color[2]) * Look.luminance);
			Own->SetScalarParameterValue(TEXT("GlowShare"), Many ? Look.share : 1.f);
			for (int32 I = 0; I < Part->GetNumMaterials(); ++I) Part->SetMaterial(I, Own);
			G.Material = Own;
			GlowMaterials.Add(Own);
		}
		Night = -1;
	}
	if (const UMaterialInstanceDynamic* Look = Many ? Cast<UMaterialInstanceDynamic>(Part->GetMaterial(0)) : nullptr;
		Look && (Look->Parent == WoodMaterial || Look->Parent == FoliageMaterial || Look->Parent == SeasonMaterial))
	{
		Plants.Add(Part);
		Part->SetWorldPositionOffsetDisableDistance(SwayReach()); // the material fades it out before
		Part->SetEvaluateWorldPositionOffset(bPlantsMove);
		Part->SetBoundsScale(1.05f);
		// To draw the shadows of a forest anew in every picture doubles its time. Only a film has it.
		if (!bFilm) Part->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
	}
	Part->RegisterComponent();
	if (V.shape == RS_SHAPE_MESH && !V.still && !V.frames && !Many)
	{
		if (!Spin) Spin = MakeUnique<FRobosimSpin>(*this, Api);
		Spin->Add(V.id, V, Part);
	}
	return Part;
}

UStaticMesh* ARobosimWorld::LoadMesh(const rs_visual& V)
{
	const FString Key = FString::Printf(TEXT("%s|%s|%d %d %d"), *Text(V.mesh), *Text(V.submesh), V.center_submesh, bStill, int32(Growth));
	if (TObjectPtr<UStaticMesh>* Known = Meshes.Find(Key)) return *Known;

	char Err[512] = "";
	const rs_mesh* Source = Api.rs_mesh_load(V.mesh, V.submesh, V.center_submesh, Err, sizeof Err);
	if (!Source)
	{
		ROBOSIM_LOG(Warning, TEXT("Cannot read mesh %s: %s"), *Text(V.mesh), UTF8_TO_TCHAR(Err));
		Meshes.Add(Key, nullptr);
		return nullptr;
	}

	UStaticMesh* Mesh = NewObject<UStaticMesh>(this);
	FMeshDescription Description;
	FillMesh(*Mesh, Description, *Source);
	Api.rs_mesh_free(Source);

	// Simpler meshes for the distance.
	TArray<TUniquePtr<FMeshDescription>> Simpler;
	TArray<const FMeshDescription*> All = {&Description};
	TArray<double> Distances;
	for (const rs_mesh_level& L : Fetch<rs_mesh_level>([&](rs_mesh_level* Out, size_t N) { return Api.rs_mesh_levels(V.mesh, Out, N); }))
	{
		if (!*L.mesh || All.Num() >= MAX_STATIC_MESH_LODS) continue;
		const rs_mesh* Far = Api.rs_mesh_load(L.mesh, "", 0, Err, sizeof Err);
		if (!Far)
		{
			ROBOSIM_LOG(Warning, TEXT("Cannot read mesh %s: %s"), *Text(L.mesh), UTF8_TO_TCHAR(Err));
			continue;
		}
		FillMesh(*Mesh, *Simpler.Add_GetRef(MakeUnique<FMeshDescription>()), *Far);
		Api.rs_mesh_free(Far);
		All.Add(Simpler.Last().Get());
		Distances.Add(L.distance);
	}

	UStaticMesh::FBuildMeshDescriptionsParams Params;
	Params.bBuildSimpleCollision = false;
	Params.bFastBuild = true;
	Params.bCommitMeshDescription = false;
#if WITH_EDITOR
	Params.bMarkPackageDirty = false;
	Mesh->SetNumSourceModels(All.Num()); // some parts of the editor look there, also after a fast build
	if (Simpler.IsEmpty())
	{
		// The full build also makes the distance fields and cards that Lumen needs.
		Params.bFastBuild = false;
		Params.bCommitMeshDescription = true;
		FMeshBuildSettings& Settings = Mesh->GetSourceModel(0).BuildSettings;
		Settings.bRecomputeNormals = false;
		Settings.bRecomputeTangents = false;
		Settings.bGenerateLightmapUVs = false;
		Settings.bUseFullPrecisionUVs = true;
	}
#endif
	Mesh->BuildFromMeshDescriptions(All, Params);
	// Unreal changes the mesh by its share of the screen; this is the share at the distance
	// in the standard view (60 degrees wide, 16:9).
	const double Size = Mesh->GetBounds().BoxExtent.Length() / 100;
	for (int32 I = 0; I < Distances.Num(); ++I) Mesh->GetRenderData()->ScreenSize[I + 1].Default = 3.08 * Size / Distances[I];
	Meshes.Add(Key, Mesh);
	return Mesh;
}

void ARobosimWorld::FillMesh(UStaticMesh& Mesh, FMeshDescription& Description, const rs_mesh& Source)
{
	const bool bFirst = Mesh.GetStaticMaterials().IsEmpty();
	FStaticMeshAttributes Attributes(Description);
	Attributes.Register();
	TPolygonGroupAttributesRef<FName> Slots = Attributes.GetPolygonGroupMaterialSlotNames();
	TVertexAttributesRef<FVector3f> Positions = Attributes.GetVertexPositions();
	TVertexInstanceAttributesRef<FVector3f> Normals = Attributes.GetVertexInstanceNormals();
	TVertexInstanceAttributesRef<FVector2f> Uvs = Attributes.GetVertexInstanceUVs();
	Uvs.SetNumChannels(2);

	for (size_t S = 0; S < Source.submesh_count; ++S)
	{
		const rs_submesh& Sub = Source.submeshes[S];
		const FName Slot(*FString::Printf(TEXT("Slot%d"), int32(S)));
		if (bFirst)
		{
			Mesh.GetStaticMaterials().Add(FStaticMaterial(MakeMaterial(Sub.diffuse, Sub.metallic, Sub.roughness, Sub.albedo_map), Slot));
			Mesh.GetStaticMaterials().Last().UVChannelData = FMeshUVChannelInfo(1.f); // textures are not streamed
		}
		const FPolygonGroupID Group = Description.CreatePolygonGroup();
		Slots[Group] = Slot;

		TArray<FVertexInstanceID> Corners;
		Corners.Reserve(Sub.vertex_count);
		for (size_t I = 0; I < Sub.vertex_count; ++I)
		{
			const float *P = Sub.positions + 3 * I, *N = Sub.normals + 3 * I;
			const FVertexID Vertex = Description.CreateVertex();
			Positions[Vertex] = FVector3f(P[0], -P[1], P[2]) * 100.f;
			const FVertexInstanceID Corner = Description.CreateVertexInstance(Vertex);
			Normals[Corner] = FVector3f(N[0], -N[1], N[2]);
			FVector2f Uv = Sub.uvs ? FVector2f(Sub.uvs[2 * I], Sub.uvs[2 * I + 1]) : FVector2f::ZeroVector;
			// How much of the sky reaches a part of a tree through its leaves: scripts/assets/trees.py. Leaves tell it in the whole
			// part of v, 64 to 95; wood, whose bark repeats, in the multiples of 128 in it, 1 to 16.
			// The whole part of u is how far a shoot of a weeping tree hangs there, in quarters of a metre.
			float Open = 1, Hang = 0;
			if (Growth == EGrowth::Leaves && Uv.Y >= 64 && Uv.Y < 96)
			{
				Open = (FMath::FloorToFloat(Uv.Y) - 64) / 31, Uv.Y = FMath::Frac(Uv.Y);
				Hang = FMath::FloorToFloat(Uv.X) / 4, Uv.X = FMath::Frac(Uv.X);
			}
			else if (Growth == EGrowth::Wood && Uv.Y >= 128)
			{
				const float Step = FMath::FloorToFloat(Uv.Y / 128);
				Open = FMath::Min((Step - 1) / 15, 1.f), Uv.Y -= 128 * Step;
			}
			Uvs.Set(Corner, 0, Uv);
			Uvs.Set(Corner, 1, FVector2f(Open, Hang));
			Corners.Add(Corner);
		}
		// Mirroring y already turns counter-clockwise into Unreal's front side.
		for (size_t I = 0; I + 2 < Sub.index_count; I += 3)
		{
			const uint32 A = Sub.indices[I], B = Sub.indices[I + 1], C = Sub.indices[I + 2];
			if (A == B || B == C || A == C) continue;
			Description.CreateTriangle(Group, {Corners[A], Corners[B], Corners[C]});
		}
	}
	FStaticMeshOperations::ComputeTriangleTangentsAndNormals(Description);
	FStaticMeshOperations::ComputeTangentsAndNormals(Description, EComputeNTBsFlags::Tangents | EComputeNTBsFlags::UseMikkTSpace);
}

UMaterialInterface* ARobosimWorld::MakeMaterial(const float* Diffuse, float Metallic, float Roughness, const char* ColorMap,
	const char* NormalMap, const char* RoughnessMap, const char* MetalnessMap, bool bGround)
{
	const FString Key = FString::Printf(TEXT("%.4f %.4f %.4f %.4f %.4f %d %d %d %d %d %.3f %s|%s|%s|%s|%s"), Diffuse[0], Diffuse[1], Diffuse[2], Metallic, Roughness,
		bGround, bStill, int32(Finish), int32(Growth), Tall, Hidden, Finish == RS_FINISH_WATER
			? *FString::Printf(TEXT("%g %g %g %g %g %g %g"), Water.clear, Water.fetch, Water.swell[0], Water.swell[1], Water.swell[2], Water.step, Water.reach) : TEXT(""), *Text(ColorMap), *Text(NormalMap), *Text(RoughnessMap), *Text(MetalnessMap));
	if (const TObjectPtr<UMaterialInterface>* Known = Materials.Find(Key)) return *Known;
	const bool bLeaves = !bGround && Finish == RS_FINISH_PLAIN && ColorMap && *ColorMap && Leaves.Contains(LoadTexture(Text(ColorMap), true));
	rs_season Year;
	// A picture without holes has a year, too: that of the wooded hills behind the end of a forest.
	const bool bSeason = !bGround && Finish == RS_FINISH_PLAIN && ColorMap && *ColorMap && SeasonMaterial && Api.rs_image_season(ColorMap, &Year);
	UMaterialInstanceDynamic* Material = UMaterialInstanceDynamic::Create(bGround ? GroundMapMaterial : bSeason ? SeasonMaterial : bLeaves ? FoliageMaterial
		: Finish == RS_FINISH_PAINT ? PaintMaterial : Finish == RS_FINISH_GLASS ? GlassMaterial
		: Finish == RS_FINISH_WATER && WaterMaterial ? WaterMaterial
		: Growth == EGrowth::Wood && WoodMaterial ? WoodMaterial : SurfaceMaterial, this);
	Materials.Add(Key, Material);
	if (Finish == RS_FINISH_WATER)
	{
		UTexture2D* Numbers = ColorMap && *ColorMap ? LoadTexture(Text(ColorMap), false) : nullptr;
		if (Numbers) Material->SetTextureParameterValue(TEXT("Map"), Numbers);
		Material->SetVectorParameterValue(TEXT("Body"), FLinearColor(Diffuse[0], Diffuse[1], Diffuse[2], Water.clear));
		const float To = FMath::DegreesToRadians(Water.swell[2]);
		Material->SetVectorParameterValue(TEXT("Swell"), FLinearColor(Water.swell[0], Water.swell[1], FMath::Cos(To), -FMath::Sin(To)));
		Material->SetVectorParameterValue(TEXT("Shape"), FLinearColor(Water.fetch, Water.step, Water.reach, Numbers ? 1 : 0));
		return Material;
	}
	if (Finish == RS_FINISH_GLASS) Material->SetScalarParameterValue(TEXT("Hidden"), Hidden);
	auto Map = [&](const TCHAR* Name, const char* File, bool bColor)
	{
		UTexture2D* Texture = File && *File ? LoadTexture(Text(File), bColor) : nullptr;
		if (Texture) Material->SetTextureParameterValue(Name, Texture);
		return Texture != nullptr;
	};
	Map(TEXT("BaseColorMap"), ColorMap, true);
	if (bSeason)
	{
		Map(TEXT("SeasonMap"), Year.picture, false);
		if (*Year.bloom) Map(TEXT("BloomMap"), Year.bloom, true);
		Material->SetVectorParameterValue(TEXT("Leaves"), FLinearColor(Year.out[0], Year.out[1], Year.turn[0], Year.turn[1]));
		Material->SetVectorParameterValue(TEXT("Falls"), FLinearColor(Year.fall[0], Year.fall[1], Year.flower[0], Year.flower[1]));
		for (int32 I = 0; I < 3; ++I)
			Material->SetVectorParameterValue(*FString::Printf(TEXT("Autumn%d"), I), FLinearColor(Year.autumn[I][0], Year.autumn[I][1], Year.autumn[I][2]));
		Material->SetVectorParameterValue(TEXT("Twig"), FLinearColor(Year.twig[0], Year.twig[1], Year.twig[2], Year.late));
	}
	Map(TEXT("NormalMap"), NormalMap, false);
	// A map replaces the number.
	if (Map(TEXT("RoughnessMap"), RoughnessMap, false)) Roughness = 1;
	if (Map(TEXT("MetallicMap"), MetalnessMap, false)) Metallic = 1;
	Material->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(Diffuse[0], Diffuse[1], Diffuse[2]));
	Material->SetScalarParameterValue(TEXT("Metallic"), Metallic);
	Material->SetScalarParameterValue(TEXT("Roughness"), Roughness);
	Material->SetScalarParameterValue(TEXT("Puddles"), bStill ? 1 : 0);
	Material->SetScalarParameterValue(TEXT("Sway"), Growth == EGrowth::None ? 0 : 1);
	Material->SetScalarParameterValue(TEXT("Tall"), Tall);
	Material->SetScalarParameterValue(TEXT("Lawn"), bStill && ColorMap && FPaths::GetCleanFilename(Text(ColorMap)).Contains(TEXT("grass")) ? 1 : 0);
	return Material;
}

namespace
{
	/** Stretches what differs from the mean of 8 x 8 pixels around it. */
	void KeepContrast(FImage& Image, float Factor)
	{
		const int32 W = Image.SizeX, H = Image.SizeY, CW = FMath::Max(W / 4, 1), CH = FMath::Max(H / 4, 1);
		const TArrayView64<FColor> Pixels = Image.AsBGRA8();
		TArray<float> Mean;
		Mean.SetNumZeroed(CW * CH);
		const auto Bright = [](const FColor& C) { return 0.3f * C.R + 0.59f * C.G + 0.11f * C.B + 1; };
		for (int32 Y = 0; Y < CH * 4; ++Y)
			for (int32 X = 0; X < CW * 4; ++X) Mean[Y / 4 * CW + X / 4] += Bright(Pixels[int64(Y) * W + X]) / 16;
		for (int32 Y = 0; Y < H; ++Y)
			for (int32 X = 0; X < W; ++X)
			{
				const float U = FMath::Clamp((X + 0.5f) / 4 - 0.5f, 0.0f, CW - 1.001f), V = FMath::Clamp((Y + 0.5f) / 4 - 0.5f, 0.0f, CH - 1.001f);
				const float* M = &Mean[int32(V) * CW + int32(U)];
				const float Around = FMath::BiLerp(M[0], M[1], M[CW], M[CW + 1], FMath::Frac(U), FMath::Frac(V));
				FColor& C = Pixels[int64(Y) * W + X];
				const float Scale = FMath::Clamp(FMath::Pow(Bright(C) / Around, Factor - 1), 0.3f, 1.8f);
				C.R = FMath::Min(C.R * Scale, 255.0f), C.G = FMath::Min(C.G * Scale, 255.0f), C.B = FMath::Min(C.B * Scale, 255.0f);
			}
	}

	/** The images of plants are sheets of 4 x 4 twigs, see scripts/assets/trees.py. */
	constexpr int32 Cells = 4;

	/** Of each twig the share of the pixels that M_Foliage draws when all its cover is multiplied by Factor, see make_materials.py. */
	double Drawn(const TStaticArray<int64, 256>& Many, double Factor)
	{
		double Sum = 0, All = 0;
		for (int32 A = 0; A < 256; ++A) Sum += Many[A] * FMath::Clamp((1.2 * FMath::Min(A * Factor / 255, 1.0) - 0.375) / 0.25, 0.0, 1.0), All += Many[A];
		return All ? Sum / All : 0;
	}

	TStaticArray<int64, 256> Covers(const FImage& Image, int32 Cell)
	{
		TStaticArray<int64, 256> Many(InPlace, 0);
		const int32 W = Image.SizeX / Cells, H = Image.SizeY / Cells;
		const TConstArrayView64<FColor> Pixels = Image.AsBGRA8();
		for (int32 Y = 0; Y < H; ++Y)
			for (int32 X = 0; X < W; ++X) ++Many[Pixels[int64(Cell / Cells * H + Y) * Image.SizeX + Cell % Cells * W + X].A];
		return Many;
	}

	/** Bare twigs and needles are narrower than a pixel of the smaller copies, whose cover is then so low that nothing would be drawn: a tree
		that one comes near to would lose its crown. So each copy shows as much of a twig as the image itself does. */
	void KeepTwigs(FImage& Image, const TArray<double>& Shares)
	{
		const int32 W = Image.SizeX / Cells, H = Image.SizeY / Cells;
		const TArrayView64<FColor> Pixels = Image.AsBGRA8();
		for (int32 Cell = 0; Cell < Shares.Num(); ++Cell)
		{
			const TStaticArray<int64, 256> Many = Covers(Image, Cell);
			if (Shares[Cell] < 0.005 || Drawn(Many, 1) >= Shares[Cell]) continue;
			double Low = 1, High = 8;
			for (int32 I = 0; I < 12; ++I)
			{
				const double Middle = (Low + High) / 2;
				(Drawn(Many, Middle) < Shares[Cell] ? Low : High) = Middle;
			}
			for (int32 Y = 0; Y < H; ++Y)
				for (int32 X = 0; X < W; ++X)
				{
					uint8& A = Pixels[int64(Cell / Cells * H + Y) * Image.SizeX + Cell % Cells * W + X].A;
					A = uint8(FMath::Min(A * High + 0.5, 255.0));
				}
		}
	}
}

UTexture2D* ARobosimWorld::LoadTexture(const FString& File, bool bColor)
{
	const FString Key = (bColor ? TEXT("c|") : TEXT("l|")) + File;
	if (TObjectPtr<UTexture2D>* Known = Textures.Find(Key)) return *Known;
	FImage Image;
	if (!FImageUtils::LoadImage(*File, Image))
	{
		ROBOSIM_LOG(Warning, TEXT("Cannot read image %s"), *File);
		return Textures.Add(Key, nullptr);
	}
	const EGammaSpace Gamma = bColor ? EGammaSpace::sRGB : EGammaSpace::Linear;
	if (!bColor) Image.GammaSpace = EGammaSpace::Linear; // take the numbers as they are
	// Roughness and metalness, when the file holds nothing but grey, take a quarter of the memory.
	const ERawImageFormat::Type Format = !bColor && Image.Format == ERawImageFormat::G8 ? ERawImageFormat::G8 : ERawImageFormat::BGRA8;
	Image.ChangeFormat(Format, Gamma);
	UTexture2D* Texture = UTexture2D::CreateTransient(Image.SizeX, Image.SizeY, Format == ERawImageFormat::G8 ? PF_G8 : PF_B8G8R8A8, NAME_None,
		TConstArrayView64<uint8>(Image.RawData.GetData(), Image.RawData.Num()));
	Texture->SRGB = bColor;
	// The smaller copies of a leaf image show as much of it as the image itself, so trees neither lose their leaves in the distance nor turn into blots.
	if (bColor)
		for (const FColor& C : Image.AsBGRA8())
			if (C.A < 85)
			{
				Leaves.Add(Texture);
				break;
			}
	TArray<double> Shares;
	const bool bTwigs = !bColor && File.EndsWith(TEXT("_season.png"));    // its cover is that of the bare twigs: without them a wood in winter is a field of poles
	if (Leaves.Contains(Texture) || bTwigs)
		for (int32 Cell = 0; Cell < Cells * Cells; ++Cell) Shares.Add(Drawn(Covers(Image, Cell), 1));
	// Without the smaller copies, surfaces flicker in the distance.
	while (Image.SizeX > 1 || Image.SizeY > 1)
	{
		FImage Half;
		Image.ResizeTo(Half, FMath::Max(Image.SizeX / 2, 1), FMath::Max(Image.SizeY / 2, 1), Format, Gamma);
		// The mean of many leaves is one flat green, but in a real crown some of them always lie in the shadow of others, however far it is:
		// what differs from its surroundings differs a little more in each smaller copy.
		if (Leaves.Contains(Texture) && Half.SizeX >= 32 && Half.SizeY >= 32) KeepContrast(Half, 1.15f);
		FTexture2DMipMap* Mip = new FTexture2DMipMap(Half.SizeX, Half.SizeY, 1);
		Texture->GetPlatformData()->Mips.Add(Mip);
		FImage Shown = Half;    // the next copy is made of the true cover
		if (Shares.Num() && Half.SizeX >= 2 * Cells && Half.SizeY >= 2 * Cells) KeepTwigs(Shown, Shares);
		Mip->BulkData.Lock(LOCK_READ_WRITE);
		FMemory::Memcpy(Mip->BulkData.Realloc(Shown.RawData.Num()), Shown.RawData.GetData(), Shown.RawData.Num());
		Mip->BulkData.Unlock();
		Image = MoveTemp(Half);
	}
	// The graphics card gets them, and no copy stays behind: the images of a forest take more than a gigabyte.
	for (FTexture2DMipMap& Mip : Texture->GetPlatformData()->Mips) Mip.BulkData.SetBulkDataFlags(BULKDATA_SingleUse);
	Texture->UpdateResource();
	return Textures.Add(Key, Texture);
}
