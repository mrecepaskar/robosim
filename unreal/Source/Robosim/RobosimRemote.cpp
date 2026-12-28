#include "RobosimRemote.h"

#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RobosimEditor.h"
#include "UnrealClient.h"

FRobosimRemote::~FRobosimRemote()
{
	UGameViewportClient::OnScreenshotCaptured().Remove(Shot);
}

void FRobosimRemote::Reply(bool bOk, const FString& Text)
{
	bBusy = false;
	const FString File = Folder / FString::FromInt(Next);
	FFileHelper::SaveStringToFile((bOk ? TEXT("ok\n") : TEXT("error\n")) + Text, *(File + TEXT(".part")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	IFileManager::Get().Delete(*(File + TEXT(".ask")));
	IFileManager::Get().Move(*(File + TEXT(".answer")), *(File + TEXT(".part")));
	++Next;
}

void FRobosimRemote::Tick()
{
	if (bBusy)
	{
		if (FPlatformTime::Seconds() < GiveUp) return;
		UGameViewportClient::OnScreenshotCaptured().Remove(Shot);
		Reply(false, TEXT("the picture did not come"));
		return;
	}
	if (bAlong && FPlatformTime::Seconds() > Along + 5) Leave(); // nobody took the picture
	const FString Ask = Folder / FString::FromInt(Next) + TEXT(".ask");
	FString Line, Answer;
	if (!IFileManager::Get().FileExists(*Ask)) return;
	TArray<FString> Words;
	if (FFileHelper::LoadFileToString(Line, *Ask)) Line.TrimEnd().ParseIntoArray(Words, TEXT("\t"), false);
	if (!Editor.World() || Words.IsEmpty()) return Reply(false, TEXT("no world, or an empty command"));
	const bool bOk = Run(Words, Answer);
	if (!bBusy) Reply(bOk, Answer);
}

bool FRobosimRemote::Run(const TArray<FString>& W, FString& Answer)
{
	auto N = [&](int32 I) { return W.IsValidIndex(I) ? FCString::Atod(*W[I]) : 0; };
	ARobosimWorld& World = *Editor.World();
	APlayerController* Player = World.GetWorld()->GetFirstPlayerController();
	const int32 Given = W.Num() - 1;
	auto Needs = [&](int32 Count) { if (Given < Count) Answer = FString::Printf(TEXT("%s needs %d values"), *W[0], Count); return Given >= Count; };
	if (W[0] == TEXT("state"))
	{
		const rs_weather Is = World.GetWeather();
		double Height = 0, Direction = 0;
		Editor.SunAngles(Height, Direction);
		const FVector Eye = Player && Player->GetPawn() ? Player->GetPawn()->GetActorLocation() / 100 : FVector::ZeroVector;
		Answer = FString::Printf(TEXT("world\t%s\nfile\t%s\ntime\t%.3f\npaused\t%d\nmodels\t%d\nselected\t%s\neye\t%.2f\t%.2f\t%.2f\n")
			TEXT("sun\t%.1f\t%.1f\nweather\t%g\t%g\t%g\t%g\t%g\t%g\nmessage\t%s\nunsaved\t%d\n"),
			*FPaths::GetBaseFilename(World.GetWorldFile()), *World.GetWorldFile(), World.SimSeconds(), World.IsPaused(), World.ModelNames().Num(), *Editor.Selected,
			Eye.X, -Eye.Y, Eye.Z, Height, Direction, Is.visibility, Is.rain, Is.clouds, Is.wet, Is.snow, Is.snow_cover, *Editor.Message, Editor.HasChanges());
		return true;
	}
	if (W[0] == TEXT("look"))
	{
		if (!Needs(6) || !Player || !Player->GetPawn()) return false;
		FVector From(N(1) * 100, -N(2) * 100, N(3) * 100), To(N(4) * 100, -N(5) * 100, N(6) * 100);
		Leave();
		if (FTransform At; Given > 6 && Editor.Pose(W[7], At))
		{
			From += At.GetLocation() - To, To = At.GetLocation();
			Before = Editor.Followed, bAlong = true, Along = FPlatformTime::Seconds();
			Editor.GoWith(W[7]);
		}
		Player->GetPawn()->SetActorLocation(From);
		Player->SetControlRotation((To - From).Rotation());
		return true;
	}
	if (W[0] == TEXT("shot"))
	{
		if (!Needs(1)) return false;
		Shoot(W[1], Given > 1 ? int32(N(2)) : 1280, Given > 2);
		return true;
	}
	if (W[0] == TEXT("weather"))
	{
		if (!Needs(6)) return false;
		rs_weather To = World.GetWeather();
		To.visibility = N(1), To.rain = N(2), To.clouds = N(3), To.wet = N(4), To.snow = N(5), To.snow_cover = N(6);
		Editor.WeatherChanged(World.GetWeather(), To);
		return true;
	}
	if (W[0] == TEXT("sun"))
	{
		double Height = 0, Direction = 0;
		if (!Needs(2)) return false;
		if (!Editor.SunAngles(Height, Direction)) { Answer = TEXT("this world has no sun"); return false; }
		Editor.SunTurned(Height, Direction, N(1), N(2));
		return true;
	}
	if (W[0] == TEXT("show"))
	{
		if (!Needs(2)) return false;
		bool* What = W[1] == TEXT("trails") ? &Editor.Show.bTrail : W[1] == TEXT("names") ? &Editor.Show.bNames : W[1] == TEXT("wind") ? &Editor.Show.bWind
			: W[1] == TEXT("radio") ? &Editor.Show.bRadio : W[1] == TEXT("map") ? &Editor.bMap : nullptr;
		if (!What) { Answer = TEXT("there are: trails, names, wind, radio, map"); return false; }
		*What = N(2) != 0;
		return true;
	}
	if (W[0] == TEXT("select") || W[0] == TEXT("focus"))
	{
		const FString Name = Given ? W[1] : FString();
		if (!Name.IsEmpty() && !World.ModelNames().Contains(Name)) { Answer = TEXT("no model called ") + Name; return false; }
		Editor.Select(Name);
		if (W[0] == TEXT("focus")) Editor.Focus();
		return true;
	}
	if (W[0] == TEXT("undo") || W[0] == TEXT("redo"))
	{
		const bool bUndo = W[0] == TEXT("undo");
		if (!(bUndo ? Editor.CanUndo() : Editor.CanRedo())) { Answer = TEXT("nothing to ") + W[0]; return false; }
		if (bUndo) Editor.Undo();
		else Editor.Redo();
		return true;
	}
	if (W[0] == TEXT("save") || W[0] == TEXT("open"))
	{
		if (!Needs(1)) return false;
		if (W[0] == TEXT("save")) Editor.Save(W[1]);
		else if (!FPaths::FileExists(W[1]) && !FPaths::DirectoryExists(W[1])) { Answer = TEXT("there is no ") + W[1]; return false; }
		else Editor.Open(W[1]);
		return true;
	}
	Answer = TEXT("unknown command ") + W[0];
	return false;
}

void FRobosimRemote::Leave()
{
	if (bAlong) Editor.GoWith(Before);
	bAlong = false;
}

void FRobosimRemote::Shoot(const FString& File, int32 Width, bool bPlain)
{
	bBusy = true;
	GiveUp = FPlatformTime::Seconds() + 10;
	Shot = UGameViewportClient::OnScreenshotCaptured().AddLambda([this, Path = File, Wide = Width](int32 W, int32 H, const TArray<FColor>& Pixels)
	{
		// Remove() destroys this function together with what it holds, so everything is copied first.
		FRobosimRemote* const Me = this;
		const FString File = Path;
		const int32 Width = Wide;
		UGameViewportClient::OnScreenshotCaptured().Remove(Me->Shot);
		FImage Whole, Small;
		Whole.Init(W, H, ERawImageFormat::BGRA8, EGammaSpace::sRGB);
		FMemory::Memcpy(Whole.RawData.GetData(), Pixels.GetData(), Whole.RawData.Num());
		for (FColor& C : Whole.AsBGRA8()) C.A = 255;
		const int32 To = FMath::Clamp(Width, 64, W);
		FImageCore::ResizeImageAllocDest(Whole, Small, To, FMath::Max(1, FMath::RoundToInt32(double(H) * To / W)));
		Me->Leave();
		const bool bOk = FImageUtils::SaveImageByExtension(*File, Small, 85);
		Me->Reply(bOk, bOk ? FString::Printf(TEXT("%d\t%d"), Small.SizeX, Small.SizeY) : TEXT("cannot write ") + File);
	});
	FScreenshotRequest::RequestScreenshot(File, !bPlain, false);
}
