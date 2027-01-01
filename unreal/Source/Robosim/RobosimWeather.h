#pragma once

#include "CoreMinimal.h"
#include "RobosimCore.h"
#include "UObject/GCObject.h"

class APostProcessVolume;
class ARobosimWorld;
class UDirectionalLightComponent;
class UExponentialHeightFogComponent;
class UMaterialInstanceDynamic;
class UMaterialParameterCollection;
class UStaticMesh;
class UStaticMeshComponent;
class UTextureRenderTarget2D;
class USkyAtmosphereComponent;
class USkyLightComponent;
class UVolumetricCloudComponent;

/**
 * Draws the weather of the core: fog, clouds before the sun, rain and snow around whoever
 * looks, wet ground and snow on it. It stays dry below a roof: a map of the highest surface around the
 * viewer tells the materials where.
 */
class FRobosimWeather : public FGCObject
{
public:
	FRobosimWeather(ARobosimWorld& Owner, const FRobosimApi& Api);
	virtual ~FRobosimWeather() override;

	/** Once a frame. `Eye` is where the viewer stands, `Moment` the time that the picture shows, nanoseconds of the simulation. */
	void Tick(const rs_world* World, uint64 SceneVersion, const FVector& Eye, UDirectionalLightComponent* Sun, int64 Moment);
	/** Tells rain and snow where the next picture's camera is and how fast it moves, m/s in Unreal's frame; before it is
	 * drawn. What is rain below can be snow higher up. */
	void LookFrom(const rs_world* World, const FVector& Place, const FVector& Velocity);
	/** For films: the month that the pictures show, whatever the world says; 0: that of the world. */
	inline static double FilmSeason = 0;
	float PlantsReach = 140; // how far from the camera plants move in the wind, metres
	/** The light of a flash in the fog. */
	void Flash(double Luminance);
	/** f-stops that the automatic exposure adds in this weather. */
	float Bias() const;
	const FVector& Eye() const { return EyeVelocity; } // of the window
	/** Where a robot's camera took a picture last, and when. */
	FVector Watched = FVector::ZeroVector;
	int64 WatchedAt = -2'000'000'000;
	/** Before the world closes: the map is made on another thread. */
	void Finish();

	virtual void AddReferencedObjects(FReferenceCollector& Collector) override;
	virtual FString GetReferencerName() const override { return TEXT("FRobosimWeather"); }

	/** Metres a second, as the plants feel it. */
	double WindSpeed() const { return Air.A; }

private:
	/** Tells the plants the time and the wind. */
	void Blow(const rs_environment& Now, int64 Moment);
	void Show(const rs_environment& Now, UDirectionalLightComponent* Sun);
	/** The clouds of the moment, where the wind has brought them. */
	void Drift(const rs_world* World, const rs_environment& Now, const FVector& Eye, int64 Moment);
	/** How much the air takes from light, per metre. */
	void Mist(double Extinction);
	/** How a camera sets itself in this weather, where so much rain falls and the air is so thick. */
	void Expose(double Falling, double Extinction);
	/** Quads all around the viewer, moved by their material: how many of the kinds 0, 1 and 2. */
	UStaticMeshComponent* MakeDrops(const TCHAR* Material, std::initializer_list<int32> Kinds);
	void MakeCover(const rs_world* World, uint64 SceneVersion, const FVector& Eye);

	ARobosimWorld& Owner;
	const FRobosimApi& Api;
	rs_weather Shown{-1, -1, -1, -1, -1, -1};
	bool bByHeight = false; // rain and snow by the temperature
	bool bShowers = false;  // it falls only below its clouds
	TObjectPtr<class UTexture2D> RainMap; // where
	int64 RainVersion = -1;
	uint32 GroundVersion = 0;  // of the map of what lies where, below that of the roofs in Cover; 0: alike everywhere
	void Lay(const rs_world* World, uint32 Version);
	FLinearColor Falls = FLinearColor(0, 0, 0, 0), Air = FLinearColor(0, 0, 0, 0);
	FLinearColor Sea{0, 0, -1, 0}; // the wind that raised the waves, m/s; the third number is below 0 at the start
	TObjectPtr<UMaterialParameterCollection> Values;
	TObjectPtr<UTextureRenderTarget2D> Cover;
	TObjectPtr<UExponentialHeightFogComponent> Fog;
	TObjectPtr<UVolumetricCloudComponent> Clouds;
	bool bAmong = false; // the viewer is as high as the clouds
	double Under = 0;    // the share of the ground that clouds hide from above
	double Threat = 0;   // a thunderstorm stands there and does not rain yet: dark
	float Exposed = 0;    // of the exposure, for the weather
	TMap<FString, float> Tried; // of the command line
	float TryOr(const TCHAR* Name, float Usual) const;
	TObjectPtr<USkyAtmosphereComponent> Haze;
	TObjectPtr<USkyLightComponent> Ambient;
	TObjectPtr<UMaterialInstanceDynamic> CloudLook, IceLook;
	struct FCloud
	{
		TObjectPtr<class UTexture2D> Order;
		TObjectPtr<class UVolumeTexture> Water;
	};
	const FCloud* LoadCloud(const FString& File);
	TMap<FString, FCloud> Volumes; // by their files
	TObjectPtr<UStaticMeshComponent> Dome; // carries the thin clouds of ice
	FVector2f Layer = FVector2f(0, 0);      // base and height of all low and middle clouds, km
	TObjectPtr<UStaticMeshComponent> Rain, Snow;
	TObjectPtr<APostProcessVolume> Look;

	FVector LastEye = FVector::ZeroVector, EyeVelocity = FVector::ZeroVector;
	double LastLook = 0;
	FLinearColor InFog = FLinearColor(-1, -1, -1); // light that the air throws to the eye besides the sky's
	double Sunlit = 0;

	struct FMap { FVector2D Corner; TArray<float> Heights; };
	TFuture<FMap> Making;
	FVector2D Middle = FVector2D(1e9, 1e9); // of the newest map, in metres and Unreal's frame
	uint64 MapVersion = 0;
	double MapTime = 0;
};
