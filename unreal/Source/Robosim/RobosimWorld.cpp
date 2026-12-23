#include "RobosimWorld.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MeshDescription.h"
#include "DynamicRHI.h"
#include "RHIStats.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "StaticMeshAttributes.h"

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
	SurfaceMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Surface.M_Surface"));
	GroundMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Robosim/M_Ground.M_Ground"));
	WhiteTexture = LoadObject<UTexture2D>(nullptr, TEXT("/Engine/EngineResources/WhiteSquareTexture.WhiteSquareTexture"));
	Shapes = {nullptr}; // by rs_shape
	for (const TCHAR* Name : {TEXT("Cube"), TEXT("Sphere"), TEXT("Cylinder"), TEXT("Plane")})
		Shapes.Add(LoadObject<UStaticMesh>(nullptr, *FString::Printf(TEXT("/Engine/BasicShapes/%s.%s"), Name, Name)));

	const FString Root = FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT(".."));
	FString Core = Root / TEXT("build/librobosim_core.so");
	FString Config = Root / TEXT("config/server.config");
	FString WorldFile = Root / TEXT("tests/drop.sdf");
	FParse::Value(FCommandLine::Get(), TEXT("RobosimCore="), Core);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimConfig="), Config);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimWorld="), WorldFile);

	FString Error;
	if (!Api.Load(Core, Error))
	{
		UE_LOG(LogRobosim, Error, TEXT("Cannot load %s: %s"), *Core, *Error);
		return;
	}
	Runner = MakeUnique<FRobosimRunner>(Api, WorldFile, Config);
}

void ARobosimWorld::EndPlay(const EEndPlayReason::Type Reason)
{
	Runner.Reset();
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
		UE_LOG(LogRobosim, Display, TEXT("%.1f fps, worst frame %.1f ms, GPU %.1f ms, real time x%.3f, physics %.3f ms/step"),
			LogFrames / LogSeconds, WorstFrame * 1e3, FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles()),
			Runner->RealTimeFactor(), Runner->StepMilliseconds());
		LogFrames = 0;
		LogSeconds = WorstFrame = 0;
	}
	rs_world* W = Runner ? Runner->World() : nullptr;
	if (!W) return;

	if (Api.rs_scene_version(W) != SceneVersion) Rebuild();

	Poses = Fetch<rs_entity_pose>([&](rs_entity_pose* Out, size_t N) { return Api.rs_poses(W, Out, N, &SimTime); });
	PoseOf.Reset();
	for (const rs_entity_pose& P : Poses)
	{
		const FTransform Pose = RobosimFrames::Pose(P.pose);
		PoseOf.Add(P.id, Pose);
		if (TObjectPtr<USceneComponent>* Part = Parts.Find(P.id))
			(*Part)->SetWorldLocationAndRotation(Pose.GetLocation(), Pose.GetRotation());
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
	for (const rs_entity& E : Fetch<rs_entity>([&](rs_entity* Out, size_t N) { return Api.rs_entities(W, Out, N); }))
		if (E.kind == RS_MODEL && E.parent == 0) Models.Add(Text(E.name), E.id);

	// Ids are never reused, so what is already drawn can stay.
	TSet<uint64> Alive;
	for (const rs_visual& V : Fetch<rs_visual>([&](rs_visual* Out, size_t N) { return Api.rs_visuals(W, Out, N); }))
	{
		Alive.Add(V.id);
		if (!Parts.Contains(V.id))
			if (UStaticMeshComponent* Part = BuildVisual(V)) Parts.Add(V.id, Part);
	}
	BuildLights();
	for (const rs_light& L : Fetch<rs_light>([&](rs_light* Out, size_t N) { return Api.rs_lights(W, Out, N); }))
		Alive.Add(L.id);
	for (auto It = Parts.CreateIterator(); It; ++It)
	{
		if (Alive.Contains(It.Key())) continue;
		if (It.Value()) It.Value()->DestroyComponent();
		It.RemoveCurrent();
	}
	UE_LOG(LogRobosim, Display, TEXT("Scene %llu: %d models, %d drawn parts, %d meshes"),
		SceneVersion, Models.Num(), Parts.Num(), Meshes.Num());
}

void ARobosimWorld::BuildLights()
{
	rs_world* W = Runner->World();
	for (const rs_light& L : Fetch<rs_light>([&](rs_light* Out, size_t N) { return Api.rs_lights(W, Out, N); }))
	{
		// The level's own sun stands in for directional lights: SDF gives no
		// physical unit, and the sky needs exactly one sun.
		if (!L.on || L.type == RS_LIGHT_DIRECTIONAL || Parts.Contains(L.id)) continue;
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
		}
		Parts.Add(L.id, Light);
	}
}

UStaticMeshComponent* ARobosimWorld::BuildVisual(const rs_visual& V)
{
	UStaticMesh* Mesh = nullptr;
	FVector Scale = FVector::OneVector;
	switch (V.shape)
	{
	case RS_SHAPE_BOX: Scale = FVector(V.size[0], V.size[1], V.size[2]); break;
	case RS_SHAPE_SPHERE: Scale = FVector(V.size[0] * 2); break;
	case RS_SHAPE_CYLINDER: Scale = FVector(V.size[0] * 2, V.size[0] * 2, V.size[1]); break;
	case RS_SHAPE_PLANE: Scale = FVector(V.size[0], V.size[1], 1); break;
	case RS_SHAPE_MESH: Scale = FVector(V.size[0], V.size[1], V.size[2]); Mesh = LoadMesh(V); break;
	default: return nullptr;
	}
	if (V.shape != RS_SHAPE_MESH) Mesh = Shapes[V.shape];
	if (!Mesh) return nullptr;

	UStaticMeshComponent* Part = NewObject<UStaticMeshComponent>(this);
	Part->SetMobility(EComponentMobility::Movable);
	Part->SetupAttachment(RootComponent);
	Part->SetStaticMesh(Mesh);
	Part->SetWorldScale3D(Scale);
	Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	if (V.shape == RS_SHAPE_PLANE && FMath::Min(V.size[0], V.size[1]) >= LargePlane)
	{
		// Planes are endless in the physics, so the ground reaches the horizon.
		Part->SetWorldScale3D(FVector(FMath::Max(V.size[0], 20000.0), FMath::Max(V.size[1], 20000.0), 1));
		Part->SetMaterial(0, GroundMaterial);
	}
	else if (V.has_material || V.shape != RS_SHAPE_MESH)
	{
		static const float Grey[4] = {0.7f, 0.7f, 0.7f, 1.f};
		UMaterialInterface* Material = V.has_material
			? MakeMaterial(V.diffuse, V.metallic, V.roughness, V.albedo_map) : MakeMaterial(Grey, 0, 0.6f, "");
		for (int32 I = 0; I < Mesh->GetStaticMaterials().Num(); ++I) Part->SetMaterial(I, Material);
	}
	Part->RegisterComponent();
	return Part;
}

UStaticMesh* ARobosimWorld::LoadMesh(const rs_visual& V)
{
	const FString Key = FString::Printf(TEXT("%s|%s|%d"), *Text(V.mesh), *Text(V.submesh), V.center_submesh);
	if (TObjectPtr<UStaticMesh>* Known = Meshes.Find(Key)) return *Known;

	char Err[512] = "";
	const rs_mesh* Source = Api.rs_mesh_load(V.mesh, V.submesh, V.center_submesh, Err, sizeof Err);
	if (!Source)
	{
		UE_LOG(LogRobosim, Warning, TEXT("Cannot read mesh %s: %s"), *Text(V.mesh), UTF8_TO_TCHAR(Err));
		Meshes.Add(Key, nullptr);
		return nullptr;
	}

	UStaticMesh* Mesh = NewObject<UStaticMesh>(this);
	FMeshDescription Description;
	FStaticMeshAttributes Attributes(Description);
	Attributes.Register();
	TPolygonGroupAttributesRef<FName> Slots = Attributes.GetPolygonGroupMaterialSlotNames();
	TVertexAttributesRef<FVector3f> Positions = Attributes.GetVertexPositions();
	TVertexInstanceAttributesRef<FVector3f> Normals = Attributes.GetVertexInstanceNormals();
	TVertexInstanceAttributesRef<FVector2f> Uvs = Attributes.GetVertexInstanceUVs();

	for (size_t S = 0; S < Source->submesh_count; ++S)
	{
		const rs_submesh& Sub = Source->submeshes[S];
		const FName Slot(*FString::Printf(TEXT("Slot%d"), int32(S)));
		Mesh->GetStaticMaterials().Add(FStaticMaterial(
			MakeMaterial(Sub.diffuse, Sub.metallic, Sub.roughness, Sub.albedo_map), Slot, Slot));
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
			if (Sub.uvs) Uvs.Set(Corner, 0, FVector2f(Sub.uvs[2 * I], Sub.uvs[2 * I + 1]));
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
	Api.rs_mesh_free(Source);

	UStaticMesh::FBuildMeshDescriptionsParams Params;
	Params.bFastBuild = true;
	Params.bBuildSimpleCollision = false;
	Params.bCommitMeshDescription = false;
	Mesh->BuildFromMeshDescriptions({&Description}, Params);
	Meshes.Add(Key, Mesh);
	return Mesh;
}

UMaterialInterface* ARobosimWorld::MakeMaterial(const float* Diffuse, float Metallic, float Roughness, const char* Map)
{
	UMaterialInstanceDynamic* Material = UMaterialInstanceDynamic::Create(SurfaceMaterial, this);
	Material->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(Diffuse[0], Diffuse[1], Diffuse[2]));
	Material->SetScalarParameterValue(TEXT("Metallic"), Metallic);
	Material->SetScalarParameterValue(TEXT("Roughness"), Roughness);
	UTexture2D* Texture = Map && *Map ? LoadTexture(Text(Map)) : nullptr;
	Material->SetTextureParameterValue(TEXT("BaseColorMap"), Texture ? Texture : WhiteTexture.Get());
	return Material;
}

UTexture2D* ARobosimWorld::LoadTexture(const FString& File)
{
	if (TObjectPtr<UTexture2D>* Known = Textures.Find(File)) return *Known;
	UTexture2D* Texture = FImageUtils::ImportFileAsTexture2D(File);
	if (!Texture) UE_LOG(LogRobosim, Warning, TEXT("Cannot read image %s"), *File);
	return Textures.Add(File, Texture);
}
