#include "RobosimGameMode.h"

#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Curves/CurveFloat.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/SkyLight.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "RobosimCapture.h"
#include "RobosimEditor.h"
#include "RobosimWeather.h"
#include "RobosimWorld.h"
#include "UnrealClient.h"

namespace { constexpr int64 VideoRate = 60; }

ARobosimGameMode::ARobosimGameMode()
{
	DefaultPawnClass = ARobosimPawn::StaticClass();
	HUDClass = ARobosimHud::StaticClass();
}

void ARobosimGameMode::StartPlay()
{
	UWorld* W = GetWorld();

	ADirectionalLight* Sun = W->SpawnActor<ADirectionalLight>(FVector::ZeroVector, FRotator(-32, 35, 0));
	Sun->SetMobility(EComponentMobility::Movable);
	UDirectionalLightComponent* SunLight = Cast<UDirectionalLightComponent>(Sun->GetLightComponent());
	SunLight->SetIntensity(75000.f); // lux, clear day
	SunLight->SetAtmosphereSunLight(true);
	SunLight->SetLightSourceAngle(0.53f);
	SunLight->SetForwardShadingPriority(1); // before the moon
	SunLight->ContactShadowLength = 40; // centimetres: leaf upon leaf, blade upon blade, finer than the shadow maps
	SunLight->ContactShadowLengthInWS = true;

	// Shines only while the sun is down.
	ADirectionalLight* Moon = W->SpawnActor<ADirectionalLight>(FVector::ZeroVector, FRotator(-50, -60, 0));
	Moon->SetMobility(EComponentMobility::Movable);
	UDirectionalLightComponent* MoonLight = Cast<UDirectionalLightComponent>(Moon->GetLightComponent());
	MoonLight->SetIntensity(0.3f); // lux, as the full moon
	MoonLight->SetLightColor(FLinearColor(0.6f, 0.75f, 1.f));
	MoonLight->SetAtmosphereSunLight(true);
	MoonLight->SetAtmosphereSunLightIndex(1);
	MoonLight->SetVisibility(false);

	W->SpawnActor<ASkyAtmosphere>();
	W->SpawnActor<AVolumetricCloud>();
	ASkyLight* Sky = W->SpawnActor<ASkyLight>();
	Sky->GetLightComponent()->SetMobility(EComponentMobility::Movable);
	Sky->GetLightComponent()->SetRealTimeCaptureEnabled(true);
	APostProcessVolume* Look = W->SpawnActor<APostProcessVolume>();
	Look->bUnbound = true;
	Look->Settings.bOverride_AutoExposureMinBrightness = true;
	Look->Settings.AutoExposureMinBrightness = 2.f; // EV100, a hall or a street with few lamps
	Look->Settings.bOverride_AutoExposureSpeedDown = true;
	Look->Settings.AutoExposureSpeedDown = 3.f; // f-stops a second
	Look->Settings.bOverride_AutoExposureMaxBrightness = true;
	Look->Settings.AutoExposureMaxBrightness = 16.f;
	Look->Settings.bOverride_AutoExposureLowPercent = Look->Settings.bOverride_AutoExposureHighPercent = true;
	Look->Settings.AutoExposureLowPercent = 15.f;  // set after real drone films, where a forest below a third of closed sky (L* 86-95) stays at 15-30;
	Look->Settings.AutoExposureHighPercent = 94.f; // the weather changes it, see RobosimWeather.cpp
	Look->Settings.bOverride_WhiteTemp = true;
	Look->Settings.bOverride_AutoExposureBias = true;
	Look->Settings.AutoExposureBias = -0.3f; // keeps white parts from burning out in the sun
	// In the shade of a forest a camera does not make a sunny day of what little light there is: its pictures are darker there, and so are the trunks.
	// By light (EV100), f-stops; only by day, see RobosimWeather.cpp.
	UCurveFloat* Shade = NewObject<UCurveFloat>(Look);
	for (const auto& [Light, Stops] : {TPair<float, float>(4, 0), {6, -1.3f}, {8, -1.0f}, {9.8f, -0.6f}, {11.2f, -0.1f}, {11.8f, -0.1f}, {12.6f, -0.1f}, {13.4f, -0.1f}}) Shade->FloatCurve.AddKey(Light, Stops);
	Look->Settings.AutoExposureBiasCurve = Shade;
	Look->Settings.bOverride_LocalExposureShadowContrastScale = true;
	Look->Settings.LocalExposureShadowContrastScale = 0.88f; // a drone camera opens its shadows a little
	Look->Settings.bOverride_ColorSaturationShadows = true;
	Look->Settings.ColorSaturationShadows = FVector4(1, 1, 1, 0.55); // and has less colour in them
	Look->Settings.bOverride_ColorCorrectionShadowsMax = true;
	Look->Settings.ColorCorrectionShadowsMax = 0.15f;
	Look->Settings.bOverride_LocalExposureHighlightContrastScale = true;
	Look->Settings.LocalExposureHighlightContrastScale = 0.88f; // and keeps the sunlit tops of trees from turning white
	Look->Settings.bOverride_MotionBlurAmount = true;
	Look->Settings.MotionBlurAmount = 0.25f;

	Robots = W->SpawnActor<ARobosimWorld>();
	Robots->Sun = SunLight;
	Robots->Moon = MoonLight;
	Super::StartPlay();

	const TCHAR* Line = FCommandLine::Get();
	FString Value;
	const bool bFilming = FParse::Value(Line, TEXT("RobosimFollow="), Value) || FParse::Value(Line, TEXT("RobosimVideo="), Value) ||
		FParse::Value(Line, TEXT("RobosimShots="), Value) || FParse::Value(Line, TEXT("RobosimPath="), Value);
	if (!bFilming || FParse::Param(Line, TEXT("RobosimEditor"))) Editor = FRobosimEditor::Create(*Robots);
}

ARobosimPawn::ARobosimPawn()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PostUpdateWork; // after the models have moved
	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(RootComponent);
	Camera->bUsePawnControlRotation = true;
	Camera->SetFieldOfView(60.f);
	GetMeshComponent()->SetVisibility(false);
	SetActorEnableCollision(false);
}

void ARobosimPawn::BeginPlay()
{
	Super::BeginPlay();
	FParse::Value(FCommandLine::Get(), TEXT("RobosimFollow="), Follow);
	bChase = FParse::Param(FCommandLine::Get(), TEXT("RobosimChase"));
	FParse::Value(FCommandLine::Get(), TEXT("RobosimPath="), PathFile);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimShots="), ShotFolder);
	FParse::Value(FCommandLine::Get(), TEXT("RobosimShotEvery="), ShotEvery);
	bTakesOnly = FParse::Param(FCommandLine::Get(), TEXT("RobosimTakes")) || FParse::Value(FCommandLine::Get(), TEXT("RobosimTakes="), TakesPace);
	FString Text;
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimCamera="), Text, false)) Offset.InitFromString(Text);
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimTarget="), Text, false)) Target.InitFromString(Text);
	FString File;
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimVideo="), File))
	{
		int32 Lines = 1080;
		FParse::Value(FCommandLine::Get(), TEXT("RobosimVideoLines="), Lines);
		Lines = FMath::Clamp(Lines, 180, 2160) / 18 * 18;
		const int32 Columns = Lines / 9 * 16;
		static_assert(ARobosimWorld::kFilmRate == VideoRate);
		const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
		// Every video has a picture for every sixtieth of a second of the simulation. A film has motion blur as well.
		int32 Samples = FParse::Param(FCommandLine::Get(), TEXT("RobosimFilm")) ? ARobosimWorld::kFilmSamples : 1;
		if (FParse::Value(FCommandLine::Get(), TEXT("RobosimFilm="), Samples)) Samples = FMath::Clamp(Samples, 1, 32);
		int32 Slow = 1;
		FParse::Value(FCommandLine::Get(), TEXT("RobosimSlow="), Slow);
		if (Mode && Mode->Robots) Mode->Robots->StartFilm(Samples, FMath::Clamp(Slow, 1, 16));
		Video = MakeShared<FRobosimVideo, ESPMode::ThreadSafe>(File, Columns, Lines, VideoRate, Samples);
		Ear.Reset(IFileManager::Get().CreateFileWriter(*FPaths::ChangeExtension(File, TEXT("wav"))));
		Recorder = NewObject<URobosimCapture>(this);
		Recorder->SetupImage(Columns, Lines, FMath::DegreesToRadians(double(Camera->FieldOfView)), 0.05, 1e6, false,
			[Out = Video](int64, TArray<uint8>&& Rgb) { Out->Write(Rgb); });
		Recorder->SetupAttachment(RootComponent);
		Recorder->SetUsingAbsoluteRotation(true);
		Recorder->RegisterComponent();
		// Nobody sees the window: to draw the world there as well would take a third of the time. Its sky lights the film, though.
		if (FParse::Param(FCommandLine::Get(), TEXT("RobosimTakes")) && FParse::Param(FCommandLine::Get(), TEXT("RenderOffscreen")))
			if (APlayerController* Window = GetWorld()->GetFirstPlayerController()) Window->bRenderPrimitiveComponents = false;
	}
	SetActorLocation(Offset);
	if (Controller) Controller->SetControlRotation((Target - Offset).Rotation());
}

void ARobosimPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
	if (Mode && Mode->Editor) Mode->Editor->Tick(DeltaSeconds);
	ARobosimWorld* Robots = Mode ? Mode->Robots : nullptr;
	if (!Robots) return;

	const bool bOnPath = AlongPath(*Robots);
	FTransform Model;
	if (!bOnPath && !Follow.IsEmpty() && Robots->FindModel(Follow, Model))
	{
		// Trails the model a little, so that its own motion stays visible.
		Target = bHasTarget ? FMath::VInterpTo(Target, Model.GetLocation(), DeltaSeconds, 5.f) : Model.GetLocation();
		bHasTarget = true;
		FVector Eye = Target + Offset;
		if (bChase)
		{
			// Stays behind the model, and turns with it softly.
			Turn = FMath::QInterpTo(Turn, FRotator(0, Model.Rotator().Yaw, 0).Quaternion(), DeltaSeconds, 1.6f);
			Eye = Target + Turn.RotateVector(Offset);
		}
		Eye.Z = FMath::Max(Eye.Z, FMath::Min(15.0, Target.Z));
		SetActorLocation(Eye);
		if (Controller) Controller->SetControlRotation((Target - Eye).Rotation());
	}

	if (Recorder && Robots->SimSeconds() > 0)
	{
		Recorder->Collect();
		const int64 Frame = Robots->FilmFrame();
		if (Robots->FilmSample() >= 0)
		{
			// A film begins with the first picture of a frame.
			if (RecorderWaking) RecorderWaking = RecorderWaking < 0 ? URobosimCapture::kWaking : RecorderWaking > 1 || Robots->FilmSample() == 0 ? RecorderWaking - 1 : 1;
			if (RecorderWaking == 0 && Frame != LastVideoFrame)
			{
				if (Frame != LastVideoFrame + 1)
					ROBOSIM_LOG(Display, TEXT("Video: second %.3f is %.3f of the simulation"), double(VideoFrames) / VideoRate, Robots->SimSeconds());
				LastVideoFrame = Frame;
				Hear(*Robots, VideoFrames++);
			}
			Recorder->FOVAngle = Camera->FieldOfView;
			Recorder->SetWorldLocationAndRotation(GetActorLocation(), GetControlRotation());
			Recorder->Shoot(Robots->SimNanoseconds(), RecorderWaking);
			if (bTakesOnly && Robots->FilmSample() == Robots->FilmSamples() - 1) GoToNextTake(*Mode->Robots);
		}
	}

	const double Now = GetWorld()->GetTimeSeconds();
	// A console command ten seconds after the start, such as ProfileGPU; in a film after half a second of it.
	FString Command;
	if (Now > 10 && !bCommanded && Robots->SimSeconds() > 0 && (!Video || VideoFrames > 30))
	{
		bCommanded = true;
		if (FParse::Value(FCommandLine::Get(), TEXT("RobosimCommand="), Command, false)) GEngine->Exec(GetWorld(), *Command);
	}
	if (!ShotFolder.IsEmpty() && Robots->SimSeconds() > 0 && Now >= NextShot)
	{
		NextShot = Now + ShotEvery;
		FScreenshotRequest::RequestScreenshot(ShotFolder / FString::Printf(TEXT("%05d.png"), Shots++), true, false);
	}
}

void ARobosimPawn::GoToNextTake(ARobosimWorld& Robots)
{
	// A film of a long run needs no pictures of what nobody will see.
	const double Time = Robots.SimSeconds();
	double Next = MAX_dbl;
	for (const TArray<FKey>& Keys : Takes)
		if (Keys[0].Time <= Time && Time < Keys.Last().Time) return;
		else if (Keys[0].Time > Time) Next = FMath::Min(Next, Keys[0].Time);
	if (Takes.IsEmpty() || Next - Time < 0.1) return;
	if (Next == MAX_dbl) FPlatformMisc::RequestExit(false);
	// While PX4 flies along, somebody may still write an earlier take: look again every quarter of a second.
	else Robots.SkipFilmTo(TakesPace > 0 ? FMath::Min(Next, Time + 0.25) : Next, TakesPace), RecorderWaking = -1;
}

void ARobosimPawn::ReadPath()
{
	const FDateTime Changed = IFileManager::Get().GetTimeStamp(*PathFile);
	TArray<FString> Lines;
	if (Changed == PathRead || !FFileHelper::LoadFileToStringArray(Lines, *PathFile)) return;
	PathRead = Changed;
	Takes.Reset();
	bWayKnown = false;
	bool bNew = true;
	for (const FString& Line : Lines)
	{
		TArray<FString> Words;
		Line.TrimStartAndEnd().ParseIntoArrayWS(Words);
		if (Words.IsEmpty() || Words[0].StartsWith(TEXT("#"))) { bNew |= Words.IsEmpty(); continue; }
		if (Words.Num() < 8) { ROBOSIM_LOG(Warning, TEXT("%s: a line needs a time, an eye, a target and a field of view: %s"), *PathFile, *Line); continue; }
		double N[8];
		for (int32 I = 0; I < 8; ++I) N[I] = FCString::Atod(*Words[I]);
		if (bNew) Takes.AddDefaulted();
		bNew = false;
		Takes.Last().Add({N[0], FVector(N[1], -N[2], N[3]) * 100, FVector(N[4], -N[5], N[6]) * 100, FMath::Clamp(N[7], 5.0, 150.0), Words.IsValidIndex(8) && Words[8] != TEXT("-") ? Words[8] : FString(),
			Words.IsValidIndex(9) ? FMath::Max(FCString::Atod(*Words[9]), 0.0) : 0, Words.IsValidIndex(10) ? FMath::Clamp(FCString::Atod(*Words[10]), 1.0, 12.99) : 0});
	}
}

namespace
{
	/** Between which points of a take a time lies, and how far on the way from one to the other. */
	struct FBetween { int32 K, Next; double Part; };

	template <typename T>
	FBetween BetweenAt(const TArray<T>& Keys, double Time)
	{
		int32 K = 0;
		while (K + 2 < Keys.Num() && Keys[K + 1].Time <= Time) ++K;
		const int32 Next = FMath::Min(K + 1, Keys.Num() - 1);
		const double Span = Keys[Next].Time - Keys[K].Time;
		return {K, Next, Span > 0 ? FMath::Clamp((Time - Keys[K].Time) / Span, 0.0, 1.0) : 0};
	}

	/** Through all points without a jump in speed; at both ends the camera comes to rest only if it is told to. */
	template <typename T, typename F>
	auto Through(const TArray<T>& Keys, const FBetween& On, F Value)
	{
		const T &A = Keys[On.K], &B = Keys[On.Next], &Before = Keys[FMath::Max(On.K - 1, 0)], &After = Keys[FMath::Min(On.K + 2, Keys.Num() - 1)];
		const double Span = B.Time - A.Time;
		const auto Leave = On.K > 0 && B.Time > Before.Time ? (Value(B) - Value(Before)) * (Span / (B.Time - Before.Time)) : Value(B) - Value(A);
		const auto Arrive = On.K + 2 < Keys.Num() && After.Time > A.Time ? (Value(After) - Value(A)) * (Span / (After.Time - A.Time)) : Value(B) - Value(A);
		return FMath::CubicInterp(Value(A), Leave, Value(B), Arrive, On.Part);
	}
}

TArray<FVector4> ARobosimPawn::WayOf(const TArray<FKey>& Keys)
{
	TArray<FVector4> Out;
	for (const FKey& Key : Keys)
		if (!Key.Model.IsEmpty() && !Key.Model.StartsWith(TEXT("@"))) return Out; // along with a model
	const int32 Pieces = FMath::Clamp(4 * (Keys.Num() - 1), 32, 256);
	for (int32 I = 0; I <= Pieces; ++I)
	{
		const FBetween On = BetweenAt(Keys, FMath::Lerp(Keys[0].Time, Keys.Last().Time, double(I) / Pieces));
		const FVector Eye = Through(Keys, On, [](const FKey& Key) { return Key.Eye; });
		const double Fov = Through(Keys, On, [](const FKey& Key) { return Key.Fov; });
		Out.Emplace(Eye, FMath::Tan(FMath::DegreesToRadians(30.0)) / FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(Fov, 5.0, 150.0) / 2)));
	}
	return Out;
}

bool ARobosimPawn::AlongPath(ARobosimWorld& Robots)
{
	if (PathFile.IsEmpty()) return false;
	if (const double Now = FPlatformTime::Seconds(); Now > NextLook) NextLook = Now + 0.25, ReadPath(); // it may be written while the film runs
	const double Time = Robots.SimSeconds();
	// No cut while the shutter is open.
	const double Began = Robots.IsFilm() ? Robots.FilmOpened() : Time;
	int32 Now = -1;
	for (int32 I = 0; I < Takes.Num(); ++I)
		if (Takes[I][0].Time <= Began) Now = I; // the last that has begun; it holds its end until the next one
	if (Now < 0) return false;
	const TArray<FKey>& Keys = Takes[Now];
	const FBetween On = BetweenAt(Keys, Time);
	const FKey &A = Keys[On.K], &B = Keys[On.Next];
	const double Part = On.Part;
	auto Curve = [&](auto Value) { return Through(Keys, On, Value); };
	FVector Eye = Curve([](const FKey& Key) { return Key.Eye; }), At = Curve([](const FKey& Key) { return Key.At; });
	const bool bCut = Now != Take;
	Take = Now;
	if (bCut || !bWayKnown) Way = WayOf(Keys), bWayKnown = true;
	if (Robots.IsFilm()) Robots.HoldTrees(Way);
	const bool bStands = A.Model.StartsWith(TEXT("@")); // the eye stands in the world and only looks at the model
	if (FTransform Model; !A.Model.IsEmpty() && Robots.FindModel(A.Model.RightChop(bStands), Model))
	{
		// Goes along with the model, a little softer than it moves: after 1/40 s of the simulation, and at steady speed always as far
		// behind, however long the steps are. Otherwise the model itself would be blurred in a film.
		constexpr double Rate = 40;
		const FVector Goal = Model.GetLocation();
		if (!bHasTarget || bCut || Time < PathTime) Lag = FVector::ZeroVector;
		else if (const double Step = Time - PathTime; Step > 0)
		{
			const double Kept = FMath::Exp(-Rate * Step);
			Lag = Lag * Kept + (Goal - PathGoal) * ((1 - Kept) / (Rate * Step));
		}
		PathGoal = Goal;
		Target = Goal - Lag;
		bHasTarget = true;
		At += Target;
		if (!bStands) Eye += Target;
	}
	else bHasTarget = false;
	PathTime = Time;
	SetActorLocation(Eye);
	if (Controller) Controller->SetControlRotation((At - Eye).Rotation());
	Camera->SetFieldOfView(float(Curve([](const FKey& Key) { return Key.Fov; })));
	if (Recorder) Recorder->SetLens(A.Stop, FVector::Dist(At, Eye) / 100, 36);
	FRobosimWeather::FilmSeason = A.Season > 0 && B.Season > 0 ? FMath::Lerp(A.Season, B.Season, Part) : 0;
	if (bCut && Recorder) Recorder->bCameraCutThisFrame = true;
	return true;
}

void ARobosimPawn::Hear(const ARobosimWorld& Robots, int64 Frame)
{
	const FRobosimRunner* Runner = Robots.GetRunner();
	if (!Ear || !Runner || !Runner->World()) return;
	if (FirstFrame < 0)
	{
		FirstFrame = Frame;
		uint32 Zero = 0, Size = 16, Rate = 48000, Bytes = Rate * 8;
		uint16 Float = 3, Channels = 2, Block = 8, Bits = 32;
		Ear->Serialize(const_cast<char*>("RIFF"), 4), *Ear << Zero;
		Ear->Serialize(const_cast<char*>("WAVEfmt "), 8), *Ear << Size << Float << Channels << Rate << Bytes << Block << Bits;
		Ear->Serialize(const_cast<char*>("data"), 4), *Ear << Zero;
	}
	const int64 Until = (Frame - FirstFrame + 1) * 48000 / VideoRate, Wanted = FMath::Min<int64>(Until - Heard, 48000);
	if (Wanted <= 0) return;
	TArray<float> Stereo;
	Stereo.SetNumZeroed(int32(Wanted * 2));
	const rs_pose Head = RobosimFrames::Pose(FTransform(GetControlRotation(), GetActorLocation()));
	Robots.GetApi().rs_listen(const_cast<rs_world*>(Runner->World()), &Head, Stereo.GetData(), size_t(Wanted));
	Ear->Serialize(Stereo.GetData(), Stereo.Num() * sizeof(float));
	Heard += Wanted;
}

void ARobosimPawn::EndPlay(const EEndPlayReason::Type Reason)
{
	if (Recorder)
	{
		Recorder->Finish();
		Video->Close();
		if (Ear)
		{
			// The length was not known when the file was begun.
			uint32 Data = uint32(FMath::Min<int64>(Heard * 8, MAX_uint32 - 64)), Riff = Data + 36;
			Ear->Seek(4), *Ear << Riff;
			Ear->Seek(40), *Ear << Data;
			Ear->Close();
		}
		ROBOSIM_LOG(Display, TEXT("Video skipped %d images"), Recorder->NumSkipped());
	}
	Super::EndPlay(Reason);
}

void ARobosimHud::DrawHUD()
{
	Super::DrawHUD();
	const ARobosimGameMode* Mode = GetWorld()->GetAuthGameMode<ARobosimGameMode>();
	if (Mode && Mode->Editor) return; // it has a status line of its own
	const FRobosimRunner* Runner = Mode && Mode->Robots ? Mode->Robots->GetRunner() : nullptr;
	FrameMs = FMath::Lerp(FrameMs, GetWorld()->GetDeltaSeconds() * 1000.0, 0.05);
	const FString Line = !Runner ? TEXT("The robosim core is not loaded, see the log")
		: Runner->HasFailed() ? TEXT("The world could not be opened, see the log")
		: !Runner->World() ? TEXT("Opening the world...")
		: FString::Printf(TEXT("sim %.2f s   real time x%.2f   physics %.2f ms/step   %.0f fps"),
			Mode->Robots->SimSeconds(), Runner->RealTimeFactor(), Runner->StepMilliseconds(),
			FrameMs > 0 ? 1000.0 / FrameMs : 0.0);
	DrawText(Line, FLinearColor::White, 24, 20, GEngine->GetMediumFont(), 1.2f);
}
