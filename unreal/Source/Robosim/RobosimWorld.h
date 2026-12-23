#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "RobosimCore.h"
#include "RobosimWorld.generated.h"

class UMaterialInterface;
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

	/** World transform of a top-level model; false if there is no such model. */
	bool FindModel(const FString& Name, FTransform& Out) const;
	const FRobosimRunner* GetRunner() const { return Runner.Get(); }
	double SimSeconds() const { return SimTime * 1e-9; }
	int64 SimNanoseconds() const { return SimTime; }

private:
	struct FCamera
	{
		rs_camera Spec;
		TArray<URobosimCapture*, TInlineAllocator<2>> Captures; // kept alive by Captures below
		int64 LastShot = -1;
	};

	void Rebuild();
	void BuildLights();
	void BuildCameras();
	void ShootCameras();
	UStaticMeshComponent* BuildVisual(const rs_visual& Visual);
	UStaticMesh* LoadMesh(const rs_visual& Visual);
	UMaterialInterface* MakeMaterial(const float* Diffuse, float Metallic, float Roughness, const char* Map);
	UTexture2D* LoadTexture(const FString& File);

	FRobosimApi Api;
	TUniquePtr<FRobosimRunner> Runner;
	uint64 SceneVersion = 0;
	int64_t SimTime = 0;
	int32 LogFrames = 0;
	float LogSeconds = 0, WorstFrame = 0;
	TArray<rs_entity_pose> Poses;
	TMap<rs_id, FTransform> PoseOf;
	TMap<FString, rs_id> Models;

	TMap<uint64, FCamera> Cameras;
	int32 LogImages = 0;

	UPROPERTY() TArray<TObjectPtr<URobosimCapture>> Captures;
	UPROPERTY() TMap<uint64, TObjectPtr<USceneComponent>> Parts;
	UPROPERTY() TMap<FString, TObjectPtr<UStaticMesh>> Meshes;
	UPROPERTY() TMap<FString, TObjectPtr<UTexture2D>> Textures;
	UPROPERTY() TObjectPtr<UMaterialInterface> SurfaceMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> GroundMaterial;
	UPROPERTY() TObjectPtr<UTexture2D> WhiteTexture;
	UPROPERTY() TArray<TObjectPtr<UStaticMesh>> Shapes;
};
