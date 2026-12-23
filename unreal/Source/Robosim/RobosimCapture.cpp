#include "RobosimCapture.h"

#include "Engine/TextureRenderTarget2D.h"
#include "RHICommandList.h"
#include "RHIGPUReadback.h"
#include "RenderingThread.h"
#include "RobosimCore.h"
#include "Tasks/Pipe.h"
#include "TextureResource.h"

#include <limits>
#include <signal.h>
#include <stdio.h>

struct FRobosimCaptureState
{
	struct FShot
	{
		int64 Time = 0;
		TUniquePtr<FRHIGPUTextureReadback> Readback;
	};
	uint32 Width = 0, Height = 0;
	double Near = 0, Far = 0;
	bool bDepth = false;
	URobosimCapture::FOnImage OnImage;
	UE::Tasks::FPipe Pipe{TEXT("RobosimImages")};
	std::atomic<int32> InFlight{0}, Delivered{0};
	// Render thread only.
	TArray<FShot> Pending;
	TArray<TUniquePtr<FRHIGPUTextureReadback>> Free;

	/** Tightly packs one image out of the mapped texture. */
	TArray<uint8> Unpack(const uint8* Source, int32 RowPixels) const
	{
		TArray<uint8> Out;
		if (bDepth)
		{
			constexpr float Inf = std::numeric_limits<float>::infinity();
			Out.SetNumUninitialized(Width * Height * sizeof(float));
			float* To = reinterpret_cast<float*>(Out.GetData());
			for (uint32 Y = 0; Y < Height; ++Y)
			{
				const float* From = reinterpret_cast<const float*>(Source) + size_t(Y) * RowPixels;
				for (uint32 X = 0; X < Width; ++X)
				{
					const float Metres = From[X] * 0.01f;
					*To++ = Metres > Far ? Inf : Metres < Near ? -Inf : Metres; // as gz-sim does
				}
			}
			return Out;
		}
		Out.SetNumUninitialized(Width * Height * 3);
		uint8* To = Out.GetData();
		for (uint32 Y = 0; Y < Height; ++Y)
		{
			const uint8* From = Source + size_t(Y) * RowPixels * 4;
			for (uint32 X = 0; X < Width; ++X, From += 4, To += 3)
			{
				To[0] = From[2];
				To[1] = From[1];
				To[2] = From[0];
			}
		}
		return Out;
	}

	static void CollectReady(const TSharedPtr<FRobosimCaptureState, ESPMode::ThreadSafe>& State, bool bWait, FRHICommandListImmediate& RHICmdList)
	{
		while (State->Pending.Num() > 0)
		{
			FShot& Shot = State->Pending[0];
			if (!Shot.Readback->IsReady())
			{
				if (!bWait) return;
				RHICmdList.BlockUntilGPUIdle();
			}
			int32 RowPixels = 0;
			const uint8* Source = static_cast<const uint8*>(Shot.Readback->Lock(RowPixels));
			TArray<uint8> Raw;
			const int32 Bytes = RowPixels * 4 * State->Height;
			if (Source) Raw.Append(Source, Bytes);
			Shot.Readback->Unlock();
			State->Free.Add(MoveTemp(Shot.Readback));
			State->Pipe.Launch(TEXT("RobosimImage"), [State, Time = Shot.Time, RowPixels, Raw = MoveTemp(Raw)]
			{
				if (Raw.Num() > 0) ++State->Delivered;
				if (Raw.Num() > 0) State->OnImage(Time, State->Unpack(Raw.GetData(), RowPixels));
				--State->InFlight;
			});
			State->Pending.RemoveAt(0);
		}
	}
};

void URobosimCapture::SetupImage(uint32 Width, uint32 Height, double HorizontalFov, double Near, double Far, bool bInDepth, FOnImage OnImage)
{
	State = MakeShared<FRobosimCaptureState, ESPMode::ThreadSafe>();
	State->Width = Width;
	State->Height = Height;
	State->Near = Near;
	State->Far = Far;
	State->bDepth = bInDepth;
	State->OnImage = MoveTemp(OnImage);

	TextureTarget = NewObject<UTextureRenderTarget2D>(this);
	if (bInDepth)
	{
		TextureTarget->InitCustomFormat(Width, Height, PF_R32_FLOAT, true);
	}
	else
	{
		// The tone mapper encodes sRGB, if not told to stay linear. An sRGB target
		// would encode a second time.
		TextureTarget->RenderTargetFormat = RTF_RGBA8;
		TextureTarget->bForceLinearGamma = false;
		TextureTarget->InitAutoFormat(Width, Height);
	}
	FOVAngle = FMath::RadiansToDegrees(HorizontalFov);
	bCaptureEveryFrame = false;
	bCaptureOnMovement = false;
	bAlwaysPersistRenderingState = true; // exposure, Lumen and anti-aliasing build up over frames
	bOverride_CustomNearClippingPlane = true;
	CustomNearClippingPlane = Near * 100.0;
	if (bInDepth)
	{
		CaptureSource = SCS_SceneDepth;
		ShowFlags.SetLighting(false);
		ShowFlags.SetPostProcessing(false);
		ShowFlags.SetAntiAliasing(false);
		ShowFlags.SetAtmosphere(false);
		ShowFlags.SetFog(false);
		ShowFlags.SetCloud(false);
	}
	else
	{
		CaptureSource = SCS_FinalColorLDR;
		PostProcessSettings.bOverride_DynamicGlobalIlluminationMethod = true;
		PostProcessSettings.DynamicGlobalIlluminationMethod = EDynamicGlobalIlluminationMethod::Lumen;
		PostProcessSettings.bOverride_ReflectionMethod = true;
		PostProcessSettings.ReflectionMethod = EReflectionMethod::Lumen;
		ShowFlags.SetMotionBlur(true);
		ShowFlags.SetTemporalAA(true);
	}
}

void URobosimCapture::Shoot(int64 SimTimeNs)
{
	if (State->InFlight >= 6)
	{
		++Skipped;
		return;
	}
	++State->InFlight;
	CaptureScene();
	FTextureRenderTargetResource* Target = TextureTarget->GameThread_GetRenderTargetResource();
	ENQUEUE_RENDER_COMMAND(RobosimReadback)([State = State, Target, SimTimeNs](FRHICommandListImmediate& RHICmdList)
	{
		FRHITexture* Texture = Target->GetRenderTargetTexture();
		if (!Texture) { --State->InFlight; return; }
		FRobosimCaptureState::FShot Shot;
		Shot.Time = SimTimeNs;
		Shot.Readback = State->Free.Num() > 0 ? State->Free.Pop() : MakeUnique<FRHIGPUTextureReadback>(TEXT("RobosimReadback"));
		RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::Unknown, ERHIAccess::CopySrc));
		Shot.Readback->EnqueueCopy(RHICmdList, Texture, FIntVector::ZeroValue, 0, FIntVector(State->Width, State->Height, 1));
		RHICmdList.Transition(FRHITransitionInfo(Texture, ERHIAccess::CopySrc, ERHIAccess::SRVMask));
		State->Pending.Add(MoveTemp(Shot));
	});
}

void URobosimCapture::Collect()
{
	ENQUEUE_RENDER_COMMAND(RobosimCollect)([State = State](FRHICommandListImmediate& RHICmdList)
	{
		FRobosimCaptureState::CollectReady(State, false, RHICmdList);
	});
}

int32 URobosimCapture::NumDelivered() const
{
	return State ? State->Delivered.load() : 0;
}

void URobosimCapture::Finish()
{
	if (!State) return;
	ENQUEUE_RENDER_COMMAND(RobosimFinish)([State = State](FRHICommandListImmediate& RHICmdList)
	{
		FRobosimCaptureState::CollectReady(State, true, RHICmdList);
		State->Free.Empty();
	});
	FlushRenderingCommands();
	State->Pipe.WaitUntilEmpty();
}

FRobosimVideo::FRobosimVideo(const FString& File, uint32 Width, uint32 Height, uint32 InRate) : Rate(InRate)
{
	signal(SIGPIPE, SIG_IGN); // a missing ffmpeg must not end the program
	const FString Quoted = TEXT("'") + File.Replace(TEXT("'"), TEXT("'\\''")) + TEXT("'");
	const FString Command = FString::Printf(TEXT("exec ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb24 -s %ux%u -r %u -i - ")
		TEXT("-c:v libx264 -preset veryfast -crf 17 -pix_fmt yuv420p -movflags +faststart %s"), Width, Height, Rate, *Quoted);
	Pipe = popen(TCHAR_TO_UTF8(*Command), "we");
}

FRobosimVideo::~FRobosimVideo()
{
	Close();
}

void FRobosimVideo::Close()
{
	if (!Pipe) return;
	const int Result = pclose(Pipe);
	Pipe = nullptr;
	UE_LOG(LogRobosim, Display, TEXT("Video closed: %lld frames, ffmpeg result %d"), Written, Result);
}

void FRobosimVideo::Write(int64 SimTimeNs, const TArray<uint8>& Rgb)
{
	if (!Pipe) return;
	if (First < 0) First = SimTimeNs;
	// A skipped image is covered by showing this one longer.
	const int64 Wanted = (SimTimeNs - First) * Rate / 1'000'000'000 + 1;
	for (; Written < Wanted; ++Written)
		if (fwrite(Rgb.GetData(), 1, Rgb.Num(), Pipe) != size_t(Rgb.Num())) return;
}
