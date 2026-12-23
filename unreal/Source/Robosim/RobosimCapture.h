#pragma once

#include "CoreMinimal.h"
#include "Components/SceneCaptureComponent2D.h"
#include "RobosimCapture.generated.h"

struct FRobosimCaptureState;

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
	/** Draws now. Skips the image when too many are still on their way. */
	void Shoot(int64 SimTimeNs);
	/** Collects finished images; call every frame. */
	void Collect();
	/** Blocks until every image has been handed over. */
	void Finish();
	int32 NumDelivered() const;
	int32 NumSkipped() const { return Skipped; }

private:
	TSharedPtr<FRobosimCaptureState, ESPMode::ThreadSafe> State;
	int32 Skipped = 0;
};

/** Pipes images into ffmpeg at a constant rate of simulation time. */
class FRobosimVideo
{
public:
	FRobosimVideo(const FString& File, uint32 Width, uint32 Height, uint32 InRate);
	~FRobosimVideo();
	void Write(int64 SimTimeNs, const TArray<uint8>& Rgb);
	/** Finishes the file. */
	void Close();

private:
	FILE* Pipe = nullptr;
	uint32 Rate;
	int64 First = -1, Written = 0;
};
