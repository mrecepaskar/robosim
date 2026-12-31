#pragma once

#include "CoreMinimal.h"
#include "Components/SceneCaptureComponent2D.h"
#include "RobosimCore.h"
#include <atomic>
#include "RobosimCapture.generated.h"

struct FRobosimCaptureState;

/** One exposure for several images that become one: each on its own would leave seams between them. */
struct FRobosimExposure
{
	std::atomic<float> Stops{-12.f}; // where a clear day is about right
	std::atomic<int32> Images{0};
	/** Moves towards the right brightness with each image. */
	void Learn(const TArray<uint8>& Rgb);
};

/**
 * Renders one image and hands its pixels over without stalling the game: the
 * copy from the GPU is collected a few frames later. Each image keeps the
 * simulation time it was drawn at.
 */
UCLASS()
class URobosimCapture : public USceneCaptureComponent2D
{
	GENERATED_BODY()

public:
	/** RGB8, or float metres for depth; rows tightly packed. Runs on a worker, images in order. */
	using FOnImage = TFunction<void(int64 SimTimeNs, TArray<uint8>&& Pixels)>;

	/** Call before registering. Distances in metres, HorizontalFov in radians. */
	void SetupImage(uint32 Width, uint32 Height, double HorizontalFov, double Near, double Far, bool bInDepth, FOnImage OnImage);
	/** The lens, the exposure and the shutter as they are set now. `Bias` is what the weather adds to the automatic brightness. */
	void Follow(const rs_camera& Spec, float Bias);
	/** Sharp only near one distance in metres; f-number 0: everywhere. The width of the sensor is in millimetres. */
	void SetLens(double FNumber, double Focus, double SensorWidth);
	/** Call after SetupImage, for images that become one. */
	void ShareExposure(TSharedPtr<FRobosimExposure, ESPMode::ThreadSafe> With);
	/**
	 * Draws now. Skips the image when too many are still on their way. A camera that slept has neither found its brightness
	 * nor the light that walls throw back: its first kWaking images count down with `Waking` and are not handed over.
	 * When the world stands still meanwhile, bStands, a camera that was awake keeps what it knows.
	 */
	void Shoot(int64 SimTimeNs, int32 Waking = 0, bool bStands = false);
	static constexpr int32 kWaking = 8;
	/** For films: waits until there is room instead of skipping an image. */
	static inline bool bPatient = false;
	/** Collects finished images; call every frame. */
	void Collect();
	/** Blocks until every image has been handed over. */
	void Finish();
	int32 NumDelivered() const;
	int32 NumSkipped() const { return Skipped; }

protected:
	virtual void OnRegister() override;

private:
	TSharedPtr<FRobosimCaptureState, ESPMode::ThreadSafe> State;
	TSharedPtr<FRobosimExposure, ESPMode::ThreadSafe> Exposure;
	int32 Skipped = 0;
	int64 LastShot = MAX_int64;
};

/** Pipes images into ffmpeg at a constant rate of simulation time. */
class FRobosimVideo
{
public:
	/** With `InSamples`, each frame of the film is the mean of so many images. */
	FRobosimVideo(const FString& File, uint32 Width, uint32 Height, uint32 InRate, int32 InSamples);
	~FRobosimVideo();
	void Write(const TArray<uint8>& Rgb);
	/** Finishes the file. */
	void Close();

private:
	FILE* Pipe = nullptr;
	uint32 Rate;
	int64 Written = 0;
	int32 Samples = 0, Taken = 0;
	TArray<uint32> Light; // of the images of this frame so far, in linear light
};
