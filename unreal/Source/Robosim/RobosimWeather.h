#pragma once

#include "CoreMinimal.h"
#include "RobosimCore.h"
#include "UObject/GCObject.h"

class APostProcessVolume;
class UDirectionalLightComponent;
class UExponentialHeightFogComponent;
class UMaterialInstanceDynamic;
class UMaterialParameterCollection;
class UStaticMesh;
class UStaticMeshComponent;
class UTextureRenderTarget2D;
class UVolumetricCloudComponent;

/**
 * Draws the weather of the core: fog, clouds before the sun, rain and snow around whoever
 * looks, wet ground and snow on it. It stays dry below a roof: a map of the highest surface around the
 * viewer tells the materials where.
 */
class FRobosimWeather : public FGCObject
{
public:
	FRobosimWeather(AActor& Owner, const FRobosimApi& Api);
	virtual ~FRobosimWeather() override;

	/** Once a frame. `Eye` is where the viewer stands. */
	void Tick(const rs_world* World, uint64 SceneVersion, const FVector& Eye, UDirectionalLightComponent* Sun);
	/** Tells rain and snow how fast the next picture's camera moves, m/s in Unreal's frame; before it is drawn. */
	void LookFrom(const FVector& Velocity);
	const FVector& Eye() const { return EyeVelocity; } // of the window
	/** Before the world closes: the map is made on another thread. */
	void Finish();

	virtual void AddReferencedObjects(FReferenceCollector& Collector) override;
	virtual FString GetReferencerName() const override { return TEXT("FRobosimWeather"); }

private:
	void Show(const rs_environment& Now, UDirectionalLightComponent* Sun);
	/** Quads all around the viewer, moved by their material: how many of the kinds 0, 1 and 2. */
	UStaticMeshComponent* MakeDrops(const TCHAR* Material, std::initializer_list<int32> Kinds);
	void MakeCover(const rs_world* World, uint64 SceneVersion, const FVector& Eye);

	AActor& Owner;
	const FRobosimApi& Api;
	rs_weather Shown{-1, -1, -1, -1, -1, -1};
	TObjectPtr<UMaterialParameterCollection> Values;
	TObjectPtr<UTextureRenderTarget2D> Cover;
	TObjectPtr<UExponentialHeightFogComponent> Fog;
	TObjectPtr<UVolumetricCloudComponent> Clouds;
	TObjectPtr<UMaterialInstanceDynamic> CloudLook;
	TObjectPtr<UStaticMeshComponent> Rain, Snow;
	TObjectPtr<APostProcessVolume> Look;

	FVector LastEye = FVector::ZeroVector, EyeVelocity = FVector::ZeroVector;
	double LastLook = 0;

	struct FMap { FVector2D Corner; TArray<float> Heights; };
	TFuture<FMap> Making;
	FVector2D Middle = FVector2D(1e9, 1e9); // of the newest map, in metres and Unreal's frame
	uint64 MapVersion = 0;
	double MapTime = 0;
};
