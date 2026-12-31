#include "RobosimCapture.h"

#include "Engine/TextureRenderTarget2D.h"
#include "Async/ParallelFor.h"
#include "HAL/PlatformProcess.h"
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
		ShowFlags.SetMotionBlur(false);
		ShowFlags.SetTemporalAA(true);
	}
}

void URobosimCapture::OnRegister()
{
	const FEngineShowFlags Mine = ShowFlags;
	Super::OnRegister(); // sets all flags back to those of a new camera
	ShowFlags = Mine;
}

void URobosimCapture::Follow(const rs_camera& Spec, float Bias)
{
	FOVAngle = FMath::RadiansToDegrees(Spec.horizontal_fov);
	if (State->bDepth) return;
	FPostProcessSettings& To = PostProcessSettings;
	if (!Exposure)
	{
		const bool bManual = Spec.manual_exposure != 0;
		To.bOverride_AutoExposureMethod = To.bOverride_AutoExposureApplyPhysicalCameraExposure = bManual;
		To.AutoExposureMethod = AEM_Manual;
		To.AutoExposureApplyPhysicalCameraExposure = false;
		To.bOverride_AutoExposureBias = bManual || Spec.stops != 0;
		To.AutoExposureBias = bManual ? Spec.stops : Bias + Spec.stops;
		// A camera that holds its exposure does not see into the shadows, either.
		To.bOverride_LocalExposureShadowContrastScale = To.bOverride_LocalExposureHighlightContrastScale = bManual;
		To.LocalExposureShadowContrastScale = To.LocalExposureHighlightContrastScale = 1;
		To.bOverride_BloomIntensity = Spec.bloom != 1;
		To.BloomIntensity = 0.675 * Spec.bloom;
		To.bOverride_LensFlareIntensity = Spec.flare != 1;
		To.LensFlareIntensity = Spec.flare;
		To.bOverride_MotionBlurAmount = To.bOverride_MotionBlurMax = To.bOverride_MotionBlurTargetFPS = Spec.shutter > 0;
		To.MotionBlurAmount = FMath::Clamp(Spec.shutter * (Spec.update_rate > 0 ? Spec.update_rate : 60), 0.0, 1.0);
		To.MotionBlurMax = 20;
		ShowFlags.SetMotionBlur(Spec.shutter > 0);
		To.MotionBlurTargetFPS = 0; // from the image before to this one
	}
	SetLens(Spec.f_number, Spec.focus, Spec.sensor_width);
}

void URobosimCapture::SetLens(double FNumber, double Focus, double SensorWidth)
{
	FPostProcessSettings& To = PostProcessSettings;
	const bool bDepthOfField = FNumber > 0;
	To.bOverride_DepthOfFieldFstop = To.bOverride_DepthOfFieldFocalDistance = To.bOverride_DepthOfFieldSensorWidth = To.bOverride_DepthOfFieldMinFstop = bDepthOfField;
	To.DepthOfFieldFstop = FNumber;
	To.DepthOfFieldMinFstop = 0;
	To.DepthOfFieldFocalDistance = Focus > 0 ? Focus * 100 : 1e7;
	To.DepthOfFieldSensorWidth = SensorWidth > 0 ? SensorWidth : 24;
	ShowFlags.SetDepthOfField(bDepthOfField);
}

void FRobosimExposure::Learn(const TArray<uint8>& Rgb)
{
	double Sum = 0;
	int32 Count = 0;
	for (int32 I = 0; I + 2 < Rgb.Num(); I += 3 * 61, ++Count)
		Sum += FMath::Pow((0.3 * Rgb[I] + 0.59 * Rgb[I + 1] + 0.11 * Rgb[I + 2]) / 255, 2.2);
	if (!Count) return;
	const double Off = FMath::Log2(0.16 / FMath::Max(Sum / Count, 1e-4));
	// Fast at first, then calm. The bounds are those of the main picture.
	const double Share = ++Images < 60 ? 0.25 : 0.04;
	Stops = FMath::Clamp(Stops + float(FMath::Clamp(Off, -3.0, 3.0) * Share), -16.f, -2.f);
}

void URobosimCapture::ShareExposure(TSharedPtr<FRobosimExposure, ESPMode::ThreadSafe> With)
{
	Exposure = With;
	State->OnImage = [With, Next = MoveTemp(State->OnImage)](int64 Time, TArray<uint8>&& Rgb)
	{
		With->Learn(Rgb);
		Next(Time, MoveTemp(Rgb));
	};
	PostProcessSettings.bOverride_AutoExposureMethod = true;
	PostProcessSettings.AutoExposureMethod = AEM_Manual;
	PostProcessSettings.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
	PostProcessSettings.AutoExposureApplyPhysicalCameraExposure = false;
	PostProcessSettings.bOverride_AutoExposureBias = true;
	// What depends on the place in the image or on its neighbours would show the edges.
	PostProcessSettings.bOverride_LocalExposureShadowContrastScale = true;
	PostProcessSettings.LocalExposureShadowContrastScale = 1;
	PostProcessSettings.bOverride_LocalExposureHighlightContrastScale = true;
	PostProcessSettings.LocalExposureHighlightContrastScale = 1;
	PostProcessSettings.bOverride_VignetteIntensity = true;
	PostProcessSettings.VignetteIntensity = 0;
	ShowFlags.SetVignette(false);
	ShowFlags.SetBloom(false);
	ShowFlags.SetLensFlares(false);
	ShowFlags.SetMotionBlur(false);
}

void URobosimCapture::Shoot(int64 SimTimeNs, int32 Waking, bool bStands)
{
	if (Exposure) PostProcessSettings.AutoExposureBias = Exposure->Stops;
	while (bPatient && State->InFlight >= 6)
	{
		Collect();
		FlushRenderingCommands();
		FPlatformProcess::SleepNoStats(0.0005f);
	}
	if (State->InFlight >= 6)
	{
		++Skipped;
		return;
	}
	// The eye adapts by the time of one frame of the window in each image. A camera with few images
	// a second would stay too bright or dark for minutes, so it gets the time since its last one.
	const bool bWakes = Waking && (!bStands || LastShot < 0 || SimTimeNs - LastShot > 1e9);
	const double Passed = bWakes || SimTimeNs < LastShot ? 10.0 : FMath::Min((SimTimeNs - LastShot) * 1e-9, 10.0);
	const double Frame = FMath::Clamp(double(GetWorld()->GetDeltaSeconds()), 1e-3, 1.0);
	// The part of a small error that one image takes away (PostProcessEyeAdaptation.cpp). With more
	// than all of it the brightness would swing.
	const auto Part = [Frame](double Speed) { return Speed / 60 / (1.5 * (1 - FMath::Pow(2.0, -Speed / 60))) * (1 - FMath::Pow(2.0, -Frame * Speed)); };
	double Speed = 3.0 * Passed / Frame; // f-stops a second
	if (double Low = 0.01, High = Speed; Part(Speed) > 0.7)
	{
		for (int32 I = 0; I < 30; ++I) (Part((Low + High) / 2) > 0.7 ? High : Low) = (Low + High) / 2;
		Speed = Low;
	}
	if (Waking ? bWakes && Waking == kWaking : Passed > 1) bCameraCutThisFrame = true; // what it saw then says nothing about now
	LastShot = SimTimeNs;
	PostProcessSettings.bOverride_AutoExposureSpeedUp = PostProcessSettings.bOverride_AutoExposureSpeedDown = true;
	PostProcessSettings.AutoExposureSpeedUp = PostProcessSettings.AutoExposureSpeedDown = float(FMath::Max(Speed, 0.01));
	if (Waking)
	{
		CaptureScene();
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

FRobosimVideo::FRobosimVideo(const FString& File, uint32 Width, uint32 Height, uint32 InRate, int32 InSamples) : Rate(InRate), Samples(InSamples)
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
	ROBOSIM_LOG(Display, TEXT("Video closed: %lld frames, ffmpeg result %d"), Written, Result);
}

void FRobosimVideo::Write(const TArray<uint8>& Rgb)
{
	if (!Pipe) return;
	if (Samples == 1)
	{
		++Written;
		fwrite(Rgb.GetData(), 1, Rgb.Num(), Pipe);
		return;
	}
	// Film sums light, not the numbers of a picture.
	static const TArray<uint16> Linear = []
	{
		TArray<uint16> T;
		for (int32 I = 0; I < 256; ++I) T.Add(uint16(FMath::RoundToInt(FLinearColor(FColor(I, I, I)).R * 65535.f)));
		return T;
	}();
	static const TArray<uint8> Shown = []
	{
		TArray<uint8> T;
		T.SetNumUninitialized(65536);
		for (int32 I = 0; I < 65536; ++I) T[I] = FLinearColor(I / 65535.f, 0, 0).ToFColor(true).R;
		return T;
	}();
	if (Light.Num() != Rgb.Num()) Light.SetNumZeroed(Rgb.Num()), Taken = 0;
	const int32 Block = Rgb.Num() / 16 + 1;
	const bool bLast = Taken + 1 == Samples;
	TArray<uint8> Out;
	if (bLast) Out.SetNumUninitialized(Rgb.Num());
	ParallelFor(16, [&](int32 B)
	{
		const int32 End = FMath::Min((B + 1) * Block, Rgb.Num());
		uint32* L = Light.GetData();
		const uint8* From = Rgb.GetData();
		for (int32 I = B * Block; I < End; ++I) L[I] = (Taken ? L[I] : 0) + Linear[From[I]];
		if (bLast) for (int32 I = B * Block; I < End; ++I) Out[I] = Shown[L[I] / Samples];
	});
	if (++Taken < Samples) return;
	Taken = 0;
	++Written;
	fwrite(Out.GetData(), 1, Out.Num(), Pipe);
}
