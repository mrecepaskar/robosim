// What the editor does besides placing models: it starts vehicles and flies them, takes models apart, lines them up, pushes them,
// sends messages, and knows the worlds of the start screen.
#include "RobosimEditor.h"

#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RobosimRemote.h"
#include "RobosimScript.h"
#include "RobosimStyle.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

using RobosimUi::ParseWords;

namespace
{
	FString Text(const char* Error) { return UTF8_TO_TCHAR(Error); }

	rs_id IdOf(const FRobosimApi& Api, rs_world* W, const FString& Name)
	{
		TArray<rs_entity> All;
		All.SetNumZeroed(Api.rs_entities(W, nullptr, 0));
		Api.rs_entities(W, All.GetData(), All.Num());
		for (const rs_entity& E : All)
			if (E.kind == RS_MODEL && E.parent == 0 && Name == UTF8_TO_TCHAR(E.name)) return E.id;
		return 0;
	}

	/** Starts a program whose words can be read from `Pipe`. */
	FProcHandle Run(const FString& Program, const FString& Words, void*& Pipe)
	{
		void* Write = nullptr;
		FPlatformProcess::CreatePipe(Pipe, Write);
		// The Python inside of this window is another one than the system's.
		const FProcHandle Process = FPlatformProcess::CreateProc(TEXT("/usr/bin/env"), *(TEXT("-u PYTHONHOME \"") + Program + TEXT("\" ") + Words), false, true, true, nullptr, 0, nullptr, Write);
		FPlatformProcess::ClosePipe(nullptr, Write);
		return Process;
	}

	FString LastLine(const FString& All)
	{
		TArray<FString> Lines;
		All.ParseIntoArrayLines(Lines);
		return Lines.Num() ? Lines.Last().TrimStartAndEnd() : FString();
	}
}

FRobosimEditor::~FRobosimEditor()
{
	for (auto& [Model, F] : Flights) FPlatformProcess::TerminateProc(F->Process, false);
}

TSharedPtr<FRobosimEditor::FAsset> FRobosimEditor::AssetOf(const FString& Model) const
{
	FString Name = Model;
	while (true)
	{
		for (const TSharedPtr<FAsset>& A : Assets)
			if (A->Name == Name) return A;
		// Copies and vehicles have a number at their end.
		int32 At;
		if (!Name.FindLastChar('_', At) || !Name.Mid(At + 1).IsNumeric()) return nullptr;
		Name.LeftInline(At);
	}
}

// The start screen

TArray<FRobosimEditor::FWorldCard> FRobosimEditor::WorldCards() const
{
	TArray<FWorldCard> Out;
	FString Read;
	TSharedPtr<FJsonObject> Known;
	if (FFileHelper::LoadFileToString(Read, *(RobosimUi::UiFolder() / TEXT("worlds.json")))) FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Read), Known);
	const FString Mine = RobosimUi::UserFolder() / TEXT("worlds");
	for (const FString& File : Worlds())
	{
		FWorldCard C;
		C.File = File;
		const FString Name = FPaths::GetBaseFilename(File);
		C.Title = Name.Replace(TEXT("_"), TEXT(" "));
		C.Title[0] = FChar::ToUpper(C.Title[0]);
		C.bOwn = File.StartsWith(Mine);
		const TSharedPtr<FJsonObject>* About = nullptr;
		if (!C.bOwn && Known && Known->TryGetObjectField(Name, About))
		{
			(*About)->TryGetStringField(TEXT("title"), C.Title);
			(*About)->TryGetStringField(TEXT("about"), C.About);
			(*About)->TryGetNumberField(TEXT("place"), C.Place);
			if (const FString Shot = RobosimUi::UiFolder() / TEXT("worlds") / Name + TEXT(".jpg"); FPaths::FileExists(Shot)) C.Picture = Shot;
		}
		else if (const FPack* P = Packs.FindByPredicate([&](const FPack& One) { return One.Worlds.Contains(Name) && File.Contains(TEXT("/") + One.Name + TEXT("/worlds/")); }))
			C.Title = P->Title, C.About = P->About, C.Picture = P->Picture;
		else C.About = C.bOwn ? TEXT("Saved ") + IFileManager::Get().GetTimeStamp(*File).ToString(TEXT("%Y-%m-%d %H:%M")) : TEXT("World of PX4");
		Out.Add(C);
	}
	// Ours with a picture first, then those of the user, then PX4's.
	Out.StableSort([](const FWorldCard& A, const FWorldCard& B) { return (A.bOwn ? 100 : A.Picture.Len() ? A.Place : 200) < (B.bOwn ? 100 : B.Picture.Len() ? B.Place : 200); });
	return Out;
}

void FRobosimEditor::Start(const FString& File, const FString& Vehicle, const FString& Datalink, const FString& Sky, const FString& Engine)
{
	bHome = false;
	const bool bOther = Engine != Physics();
	// Read when a world opens; empty words count as none.
	if (bOther) FPlatformMisc::SetEnvironmentVar(TEXT("ROBOSIM_PHYSICS"), *Engine);
	if (bOther || !FPaths::IsSamePath(File, Robots->GetWorldFile()) || HasChanges()) Open(File);
	Later = FLater{Vehicle, Datalink, Sky, FPlatformTime::Seconds()};
}

void FRobosimEditor::OpenedAnother(const FString& Path)
{
	for (auto& [Model, F] : Flights) FPlatformProcess::TerminateProc(F->Process, false);
	Flights.Reset(), Trails.Reset(), FirstSeen.Reset(), Links.Reset(), Context.Reset();
	bFlyTo = false, bLookAtWorld = true;
	Plans.Reset(), Planning.Reset(), PlanHeld = INDEX_NONE, Drawing = EDraw::None, Corners.Reset(), Aim.Reset();
	// Agents and other programs read there what runs.
	const FString Session = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_SESSION"));
	FString Content, Name, Rest;
	if (Session.IsEmpty() || !FFileHelper::LoadFileToString(Content, *Path)) return;
	if (Content.Split(TEXT("<world"), nullptr, &Rest) && Rest.Split(TEXT("name="), nullptr, &Rest) && Rest.Len()) Name = Rest.Mid(1, Rest.Find(Rest.Left(1), ESearchCase::CaseSensitive, ESearchDir::FromStart, 1) - 1);
	FFileHelper::SaveStringToFile(FString::Printf(TEXT("world=%s\nworld_name=%s\n"), *Path, *Name), *(Session / TEXT("info")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
		&IFileManager::Get(), FILEWRITE_Append);
}

// Flying

void FRobosimEditor::Fly(const FString& Vehicle, const FString& Model, const TOptional<FTransform>& At, const FString& Datalink)
{
	if (!CanFly()) return Say(TEXT("PX4 is started by the program robosim; this window was opened without it"), true);
	FString Words = FString::Printf(TEXT("--join %s"), *Vehicle);
	if (Datalink.IsEmpty()) Words += TEXT(" --no-gcs");
	else Words += TEXT(" --datalink ") + Datalink;
	FString Name = Model;
	if (!Model.IsEmpty()) Words += TEXT(" --model ") + Model;
	else
	{
		int32 Free = 0;
		TSet<FString> Taken(Robots->ModelNames());
		for (const auto& [Other, F] : Flights) Taken.Add(Other), ++Free;
		Name = FString::Printf(TEXT("%s_%d"), *Vehicle, Free);
		if (At)
		{
			const rs_pose P = RobosimFrames::Pose(*At);
			const double Yaw = FMath::Atan2(2 * (P.q[0] * P.q[3] + P.q[1] * P.q[2]), 1 - 2 * (P.q[2] * P.q[2] + P.q[3] * P.q[3]));
			Words += FString::Printf(TEXT(" --at %.3f,%.3f,%.3f,0,0,%.4f"), P.p[0], P.p[1], P.p[2], Yaw);
		}
	}
	if (Flights.Contains(Name)) return Say(Name + TEXT(" flies with PX4 already"), true);
	const TSharedRef<FFlight> F = MakeShared<FFlight>();
	F->Vehicle = Vehicle;
	F->Process = Run(Launcher, Words, F->Pipe);
	if (!F->Process.IsValid()) return Say(TEXT("Cannot start ") + Launcher, true);
	Flights.Add(Name, F);
	Say(TEXT("PX4 starts for ") + Name);
}

void FRobosimEditor::StopFlight(const FString& Model)
{
	TSharedPtr<FFlight> F;
	if (!Flights.RemoveAndCopyValue(Model, F)) return;
	FPlatformProcess::TerminateProc(F->Process, false); // the launcher ends its PX4
	FPlatformProcess::ClosePipe(F->Pipe, nullptr);
	Say(TEXT("PX4 of ") + Model + TEXT(" ended"));
}

void FRobosimEditor::Do(const FString& Words, const FString& Shown)
{
	if (Doing.IsValid() && FPlatformProcess::IsProcRunning(Doing))
	{
		// Another order takes the place of one that only waits for its end.
		FPlatformProcess::TerminateProc(Doing, false);
		FPlatformProcess::ClosePipe(DoingPipe, nullptr);
		Doing.Reset();
	}
	DoingSaid.Reset();
	DoingWhat = Shown.IsEmpty() ? Words : Shown;
	FPlatformMisc::SetEnvironmentVar(TEXT("ROBOSIM_VEHICLE"), *Selected);
	Doing = Run(Launcher, TEXT("do ") + Words, DoingPipe);
	Say(DoingWhat + TEXT(" ..."));
}

void FRobosimEditor::FlyTo(const FVector& Point)
{
	bFlyTo = false;
	FTransform At;
	if (!Pose(Selected, At)) return;
	const rs_pose P = RobosimFrames::Pose(FTransform(Point));
	// As high as it flies now, but not into what was clicked.
	const double Height = FMath::Max(At.GetLocation().Z / 100, P.p[2] + 2);
	Do(FString::Printf(TEXT("fly_to \"to=[%.2f,%.2f,%.2f]\""), P.p[0], P.p[1], Height));
}

void FRobosimEditor::LookAtWorld()
{
	FString Read;
	TSharedPtr<FJsonObject> Known;
	const TSharedPtr<FJsonObject>* About = nullptr;
	const TArray<TSharedPtr<FJsonValue>>* N = nullptr;
	if (!FFileHelper::LoadFileToString(Read, *(RobosimUi::UiFolder() / TEXT("worlds.json"))) || !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Read), Known) || !Known) return;
	if (!Known->TryGetObjectField(FPaths::GetBaseFilename(Robots->GetWorldFile()), About) || !(*About)->TryGetArrayField(TEXT("view"), N) || N->Num() != 6) return;
	const auto Place = [N](int32 I) { return FVector((*N)[I]->AsNumber(), -(*N)[I + 1]->AsNumber(), (*N)[I + 2]->AsNumber()) * 100; };
	APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	if (!Player || !Player->GetPawn()) return;
	Player->SetControlRotation((Place(3) - Place(0)).Rotation());
	Player->GetPawn()->SetActorLocation(Place(0));
}

FLinearColor FRobosimEditor::TrailColor(const FString& Name) const
{
	int32 Nth = 0;
	for (const auto& [Other, Way] : Trails) Nth += Other < Name;
	return FLinearColor::MakeFromHSV8(uint8(25 + Nth * 99), Nth % 2 ? 150 : 220, 255); // 25: the orange of the window; 99 of 256 keeps neighbours apart
}

void FRobosimEditor::TickTools(float)
{
	const double Time = FPlatformTime::Seconds();
	TickPacks();
	if (bLookAtWorld && Robots->ModelNames().Num()) bLookAtWorld = false, LookAtWorld();
	if (Later && Time > Later->Since + 1 && Robots->ModelNames().Num())
	{
		const FLater L = *Later;
		Later.Reset();
		if (!L.Sky.IsEmpty()) Tell("weather", TEXT("sky=") + L.Sky);
		if (!L.Vehicle.IsEmpty())
		{
			Fly(L.Vehicle, FString(), FTransform(FVector(0, 0, 0)), L.Datalink);
			Select(L.Vehicle + TEXT("_0"));
		}
	}
	if (Time > TrailRead + 0.05)
	{
		TrailRead = Time;
		// Where the vehicles flew is always known, for the map; of others only while it is shown.
		TArray<FString> All = Show.bTrail ? Selection() : TArray<FString>();
		for (const auto& [Model, F] : Flights) All.AddUnique(Model);
		if (const FString File = Robots->GetWorldFile(); File != PlaysOf) PlaysOf = File, bPlays = FPaths::FileExists(File / TEXT("state.tlog")), FirstSeen.Reset();
		if (Show.bTrail) // of a recording, or flown by other programs
			for (const FString& Name : Robots->ModelNames())
			{
				const auto Asset = AssetOf(Name);
				if (!bPlays && !(Asset && Asset->bFlies)) continue;
				if (FTransform At; Pose(Name, At) && FVector::Dist(FirstSeen.FindOrAdd(Name, At.GetLocation()), At.GetLocation()) > 300) All.AddUnique(Name);
			}
		for (const FString& Name : All)
			if (FTransform At; Pose(Name, At))
			{
				TArray<FVector>& Way = Trails.FindOrAdd(Name);
				if (Way.IsEmpty() || FVector::Dist(Way.Last(), At.GetLocation()) > (bPlays || Trails.Num() > 4 ? 150 : 5)) Way.Add(At.GetLocation());
				if (Way.Num() > 6000) // the older half gets coarser, and the start stays
				{
					TArray<FVector> Thin;
					for (int32 I = 0; I < Way.Num(); ++I)
						if (I > Way.Num() / 2 || I % 2 == 0) Thin.Add(Way[I]);
					Way = MoveTemp(Thin);
				}
			}
	}
	if (!Show.bTrail)
		for (auto It = Trails.CreateIterator(); It; ++It)
			if (!Flights.Contains(It->Key)) It.RemoveCurrent();
	if (Time > AgentRead + 0.5) AgentRead = Time, ReadAgent();
	if (Show.bRadio && Time > LinksRead + 0.5) LinksRead = Time, ReadLinks();
	if (!Show.bRadio) Links.Reset();
	if (ReadAgain > 0 && Time > ReadAgain)
	{
		ReadAgain = 0;
		if (!SettingsOf.IsEmpty() && Robots->ModelNames().Contains(SettingsOf)) OpenSettings(SettingsOf);
	}
	if (Time < ToolsRead + 0.2) return;
	ToolsRead = Time;
	for (auto It = Flights.CreateIterator(); It; ++It)
	{
		FFlight& F = *It->Value;
		const FString New = FPlatformProcess::ReadPipe(F.Pipe);
		F.Said = (F.Said + New).Right(6000);
		if (!F.bReady && F.Said.Contains(TEXT("Ready for takeoff"))) F.bReady = true, Say(It->Key + TEXT(" is ready to take off"));
		if (FTransform At; !F.bAsked && Pose(It->Key, At)) F.bAsked = true, Select(It->Key), Focus(), GoWith(It->Key);
		if (FPlatformProcess::IsProcRunning(F.Process)) continue;
		Say(TEXT("PX4 of ") + It->Key + TEXT(" ended: ") + LastLine(F.Said), true);
		FPlatformProcess::ClosePipe(F.Pipe, nullptr);
		It.RemoveCurrent();
	}
	if (Doing.IsValid())
	{
		DoingSaid += FPlatformProcess::ReadPipe(DoingPipe);
		if (!FPlatformProcess::IsProcRunning(Doing))
		{
			int32 Code = 0;
			FPlatformProcess::GetProcReturnCode(Doing, &Code);
			DoingSaid += FPlatformProcess::ReadPipe(DoingPipe);
			FPlatformProcess::ClosePipe(DoingPipe, nullptr);
			Doing.Reset();
			TArray<FString> Lines;
			DoingSaid.ParseIntoArrayLines(Lines);
			Say(Lines.Num() ? Lines[0] : DoingWhat + TEXT(": done"), Code != 0);
		}
	}
}

// Radio links

void FRobosimEditor::ReadLinks()
{
	Links.Reset();
	FString Answer;
	if (!Robots->Tell("radio", TEXT("links"), Answer)) return;
	TMap<FString, FVector> Places;
	const auto Place = [&](const FString& Radio, FVector& Out)
	{
		if (const FVector* Known = Places.Find(Radio)) { Out = *Known; return true; }
		FString Model, Name, Said;
		FTransform At;
		if (Radio.Split(TEXT("/"), &Model, &Name) && Pose(Model, At)) Out = At.GetLocation();
		else if (Robots->Tell("radio", TEXT("radio=") + Radio, Said))
		{
			for (const auto& [K, V] : ParseWords(Said))
				if (K == TEXT("place"))
				{
					TArray<FString> N;
					V.ParseIntoArray(N, TEXT(","));
					if (N.Num() == 3) Out = FVector(FCString::Atod(*N[0]), -FCString::Atod(*N[1]), FCString::Atod(*N[2])) * 100;
				}
		}
		else return false;
		Places.Add(Radio, Out);
		return true;
	};
	for (const auto& [K, V] : ParseWords(Answer))
	{
		if (K != TEXT("link")) continue;
		TArray<FString> W;
		V.ParseIntoArrayWS(W);
		if (W.Num() < 7 || W[0] > W[1]) continue; // one way of the two is enough for the picture
		FRadioLink L;
		L.From = W[0], L.To = W[1];
		L.Distance = FCString::Atod(*W[2]), L.Power = FCString::Atod(*W[3]), L.Margin = FCString::Atod(*W[4]), L.Loss = FCString::Atod(*W[5]), L.Blocked = FCString::Atod(*W[6]);
		if (Place(L.From, L.A) && Place(L.To, L.B)) Links.Add(L);
	}
}

// Models together

void FRobosimEditor::Align(int32 Along, int32 How)
{
	const auto Box = [this](const FString& Name)
	{
		FTransform At;
		const FBox Own = Robots->ModelBox(Name);
		if (!Pose(Name, At)) return FBox(ForceInit);
		return Own.IsValid ? Own.TransformBy(At) : FBox(At.GetLocation(), At.GetLocation());
	};
	const auto Edge = [&](const FBox& B)
	{
		// SDF's y points the other way.
		const bool bUpper = (How > 0) != (Along == 1);
		return How == 0 ? B.GetCenter()[Along] : bUpper ? B.Max[Along] : B.Min[Along];
	};
	const FBox First = Box(Selected);
	if (!First.IsValid || Others.IsEmpty()) return Say(TEXT("Select several models: the others line up with the last one"), true);
	FPoses Old, New;
	for (const FString& Name : Others)
	{
		FTransform At;
		if (!Pose(Name, At)) continue;
		Old.Emplace(Name, At);
		FVector Way = FVector::ZeroVector;
		Way[Along] = Edge(First) - Edge(Box(Name));
		At.AddToTranslation(Way);
		New.Emplace(Name, At);
	}
	SetPoses(New);
	Did(TEXT("Lined up"), [this, Old] { SetPoses(Old); }, [this, New] { SetPoses(New); });
}

void FRobosimEditor::ToGround()
{
	FPoses Old, New;
	for (const FString& Name : Selection())
	{
		FTransform At;
		const FBox Own = Robots->ModelBox(Name);
		if (!Pose(Name, At) || !Own.IsValid) continue;
		const FBox Box = Own.TransformBy(At);
		// The first surface below that is not its own.
		FVector From(Box.GetCenter().X, Box.GetCenter().Y, Box.Min.Z + 1);
		ARobosimWorld::FHit Hit;
		for (int32 Try = 0; Try < 20 && Robots->Raycast(From, FVector::DownVector, Hit) && Hit.Model == Name; ++Try) From = Hit.Point + FVector(0, 0, -1);
		if (Hit.Model == Name || Hit.Point.IsZero()) continue;
		Old.Emplace(Name, At);
		At.AddToTranslation(FVector(0, 0, Hit.Point.Z - Box.Min.Z));
		New.Emplace(Name, At);
	}
	if (New.IsEmpty()) return Say(TEXT("There is nothing below it"), true);
	SetPoses(New);
	Did(TEXT("Put on the ground"), [this, Old] { SetPoses(Old); }, [this, New] { SetPoses(New); });
}

void FRobosimEditor::Copy()
{
	const FKeptList Models = Keep();
	if (Models->IsEmpty()) return;
	Edit([Models](const FRobosimApi& Api, rs_world* W) { return ReadTexts(Api, W, *Models); }, [this, Models]
	{
		Copied = Models;
		Say(FString::Printf(TEXT("Copied %d: Ctrl+V puts it where you look"), Models->Num()));
	});
}

void FRobosimEditor::Paste()
{
	FVector Point;
	if (!Copied || !PointUnder(Context ? *Context : FVector2D(0.5, 0.6), Point)) return;
	const FKeptList Models = MakeShared<TArray<FKept>, ESPMode::ThreadSafe>(*Copied);
	const FVector First = (*Models)[0].At.GetLocation();
	for (FKept& M : *Models)
	{
		M.Name.Empty();
		M.At.AddToTranslation(FVector(Point.X - First.X, Point.Y - First.Y, 0));
	}
	Spawn(Models, [this, Models] { Did(TEXT("Pasted"), [this, Models] { Remove(Models); }, [this, Models] { Spawn(Models); }); });
}

void FRobosimEditor::Reset()
{
	Edit([](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		return Api.rs_reset(W, Error, sizeof Error) ? Text(Error) : FString();
	}, [this]
	{
		Hands.Forget(), Insight.Forget(), Trails.Reset();
		Say(Flights.Num() ? TEXT("Back at the start. PX4 does not like that: stop it and start it again") : TEXT("Everything is back at its start"));
	});
}

void FRobosimEditor::Push(const FVector& Force, const FVector& Torque, double Seconds, bool bOwnFrame)
{
	if (Selected.IsEmpty()) return;
	const FString Words = FString::Printf(TEXT("model=\"%s\" force=%g,%g,%g torque=%g,%g,%g seconds=%g body=%s"), *Selected, Force.X, Force.Y, Force.Z, Torque.X, Torque.Y, Torque.Z, Seconds,
		bOwnFrame ? TEXT("yes") : TEXT("no"));
	if (!Tell("push", Words).IsEmpty()) Say(Robots->IsPaused() ? TEXT("Pushed; it moves when the time runs: Space") : TEXT("Pushed"));
}

void FRobosimEditor::Publish(const FString& Topic, const FString& Type, const FString& Words)
{
	FString Plain = Words.Replace(TEXT("\""), TEXT("'")); // both are quotes for protobuf, only one of them for us
	Plain.ReplaceCharInline('\n', ' ');
	const FString Answer = Tell("publish", FString::Printf(TEXT("topic=%s type=%s message=\"%s\""), *Topic, *Type, *Plain));
	if (!Answer.IsEmpty()) Say(Answer.Contains(TEXT("heard=yes")) ? TEXT("Sent on ") + Topic : TEXT("Sent on ") + Topic + TEXT(", but nobody listens there"));
}

bool FRobosimEditor::OnEarth(const FVector& Point, double& Latitude, double& Longitude) const
{
	const rs_environment E = Robots.IsValid() ? Robots->GetEnvironment() : rs_environment{};
	if (!E.has_origin) return false;
	const double Turn = FMath::DegreesToRadians(E.heading), X = Point.X / 100, Y = -Point.Y / 100;
	const double East = X * FMath::Cos(Turn) - Y * FMath::Sin(Turn), North = X * FMath::Sin(Turn) + Y * FMath::Cos(Turn), S = FMath::Square(FMath::Sin(FMath::DegreesToRadians(E.latitude)));
	const double M = 1 - 0.00669438 * S;
	Latitude = E.latitude + FMath::RadiansToDegrees(North * FMath::Pow(M, 1.5) / (6378137 * (1 - 0.00669438)));
	Longitude = E.longitude + FMath::RadiansToDegrees(East * FMath::Sqrt(M) / (6378137 * FMath::Cos(FMath::DegreesToRadians(E.latitude))));
	return true;
}

// A model taken apart

void FRobosimEditor::ReadParts(const TSharedRef<TArray<rs_part>, ESPMode::ThreadSafe>& Found)
{
	Parts.Reset();
	for (const rs_part& P : *Found)
	{
		const TSharedRef<FPart> One = MakeShared<FPart>(FPart{Text(P.path), Text(P.kind), Text(P.name), Text(P.detail), P.parent});
		One->Depth = Parts.IsValidIndex(P.parent) ? Parts[P.parent]->Depth + 1 : 0;
		if (One->Kind == TEXT("plugin"))
			if (int32 At; One->Name.FindLastChar(':', At)) One->Name.RightChopInline(At + 1);
		Parts.Add(One);
	}
}

const FRobosimEditor::FPart* FRobosimEditor::ChosenPart() const
{
	const TSharedPtr<FPart>* Found = Parts.FindByPredicate([this](const TSharedPtr<FPart>& P) { return P->Path == Part; });
	return Found ? Found->Get() : nullptr;
}

void FRobosimEditor::ChoosePart(const FString& Path)
{
	Part = Path;
	if (Path.IsEmpty() || Path.StartsWith(TEXT("!"))) return Form.Reset();
	if (Path != TEXT("*") && !ChosenPart()) { Part.Reset(); return Form.Reset(); } // it went
	const FKeptList Kept = Keep();
	if (Kept->IsEmpty()) return;
	Kept->SetNum(1);
	const TSharedRef<TArray<rs_setting>, ESPMode::ThreadSafe> Found = MakeShared<TArray<rs_setting>, ESPMode::ThreadSafe>();
	Edit([Kept, Found, At = Path == TEXT("*") ? FString() : Path](const FRobosimApi& Api, rs_world* W)
	{
		const FString Unread = ReadTexts(Api, W, *Kept);
		if (!Unread.IsEmpty()) return Unread;
		char Error[512] = "";
		const FTCHARToUTF8 Sdf(*(*Kept)[0].Sdf), Which(*At);
		Found->SetNumZeroed(Api.rs_part_settings(Sdf.Get(), Which.Get(), nullptr, 0, Error, sizeof Error));
		Api.rs_part_settings(Sdf.Get(), Which.Get(), Found->GetData(), Found->Num(), Error, sizeof Error);
		return Text(Error);
	}, [this, Found, Path]
	{
		if (Part != Path) return;
		Form.Reset();
		for (const rs_setting& S : *Found)
		{
			const FString Where = Text(S.path), Value = Text(S.value);
			// One that the long list has as well is the same thing, with what is typed already.
			const TSharedPtr<FSetting>* Known = Settings.FindByPredicate([&](const TSharedPtr<FSetting>& Other) { return Other->Path == Where; });
			Form.Add(Known ? *Known : MakeShared<FSetting>(FSetting{Where, Text(S.group), Text(S.name), Value, Text(S.about), Value}));
			Form.Last()->Label = Text(S.name);
		}
	});
}

const TArray<FRobosimEditor::FPartKind>& FRobosimEditor::PartKinds()
{
	static const TArray<FPartKind> All = {
		{TEXT("Box"), TEXT("box"), TEXT("Shape")}, {TEXT("Cylinder"), TEXT("cylinder"), TEXT("Shape")}, {TEXT("Sphere"), TEXT("circle"), TEXT("Shape")}, {TEXT("Mesh"), TEXT("shapes"), TEXT("Shape")},
		{TEXT("Fixed link"), TEXT("link-2"), TEXT("Body")}, {TEXT("Turning link"), TEXT("rotate-3d"), TEXT("Body")}, {TEXT("Sliding link"), TEXT("move"), TEXT("Body")},
		{TEXT("Camera"), TEXT("camera"), TEXT("Sensor")}, {TEXT("Depth camera"), TEXT("scan-line"), TEXT("Sensor")}, {TEXT("Colour and depth"), TEXT("camera"), TEXT("Sensor")},
		{TEXT("Thermal camera"), TEXT("thermometer"), TEXT("Sensor")}, {TEXT("Segmentation"), TEXT("layers"), TEXT("Sensor")}, {TEXT("LiDAR 2D"), TEXT("radar"), TEXT("Sensor")}, {TEXT("LiDAR 3D"), TEXT("radar"), TEXT("Sensor")},
		{TEXT("IMU"), TEXT("axis-3d"), TEXT("Sensor")}, {TEXT("GNSS"), TEXT("satellite-dish"), TEXT("Sensor")}, {TEXT("Barometer"), TEXT("gauge"), TEXT("Sensor")}, {TEXT("Compass"), TEXT("compass"), TEXT("Sensor")},
		{TEXT("Altimeter"), TEXT("arrow-up"), TEXT("Sensor")}, {TEXT("Airspeed"), TEXT("wind"), TEXT("Sensor")}, {TEXT("Contact"), TEXT("crosshair"), TEXT("Sensor")},
		{TEXT("Lamp"), TEXT("lightbulb"), TEXT("Light")}, {TEXT("Headlight"), TEXT("lamp"), TEXT("Light")},
		{TEXT("Joint controller"), TEXT("sliders-horizontal"), TEXT("Plugin")}, {TEXT("Joint states"), TEXT("chart-line"), TEXT("Plugin")}, {TEXT("Odometry"), TEXT("map-pin"), TEXT("Plugin")},
		{TEXT("Wheels, left and right"), TEXT("car"), TEXT("Plugin")}, {TEXT("Velocity control"), TEXT("move"), TEXT("Plugin")}, {TEXT("Radio"), TEXT("radio-tower"), TEXT("Radio")}};
	return All;
}

void FRobosimEditor::AddPart(const FString& What)
{
	const FString Model = SettingsOf;
	if (Model.IsEmpty()) return;
	if (What == TEXT("Radio"))
	{
		const FString After = TEXT("model=\"") + Model + TEXT("\" profile=esp32c5_6m");
		if (Tell("radio", After).IsEmpty()) return;
		Told("radio", TEXT("model=\"") + Model + TEXT("\" remove"), After, TEXT("Gave ") + Model + TEXT(" a radio"));
		return OpenSettings(Model);
	}
	// The link that is chosen, or that the chosen part belongs to; otherwise the first one.
	const FPart* Link = nullptr;
	const FPart* Joint = nullptr;
	for (const FPart* P = ChosenPart(); P && !Link; P = Parts.IsValidIndex(P->Parent) ? Parts[P->Parent].Get() : nullptr)
	{
		if (P->Kind == TEXT("link")) Link = P;
		if (P->Kind == TEXT("joint")) Joint = P;
	}
	for (const TSharedPtr<FPart>& P : Parts)
	{
		if (!Link && P->Kind == TEXT("link")) Link = P.Get();
		if (!Joint && P->Kind == TEXT("joint") && P->Detail != TEXT("fixed")) Joint = P.Get();
	}
	if (!Link) return Say(TEXT("This model has no link of its own"), true);
	const FString Into = Link->Path, Up = Parts.IsValidIndex(Link->Parent) ? Parts[Link->Parent]->Path : FString();
	FString Xml, At = Into;
	const auto Shape = [](const TCHAR* Name, const TCHAR* Geometry)
	{
		return FString::Printf(TEXT("<x><visual name='%s'><geometry>%s</geometry><material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material></visual>"
			"<collision name='%s'><geometry>%s</geometry></collision></x>"), Name, Geometry, Name, Geometry);
	};
	const auto Camera = [](const TCHAR* Name, const TCHAR* Type, const TCHAR* More = TEXT(""))
	{
		return FString::Printf(TEXT("<sensor name='%s' type='%s'><pose>0.1 0 0.1 0 0 0</pose><always_on>1</always_on><update_rate>30</update_rate><camera><horizontal_fov>1.2</horizontal_fov>"
			"<image><width>1280</width><height>720</height></image><clip><near>0.05</near><far>200</far></clip>%s</camera></sensor>"), Name, Type, More);
	};
	const auto Beams = [](const TCHAR* Name, int32 Rows, double Tilt)
	{
		return FString::Printf(TEXT("<sensor name='%s' type='gpu_lidar'><pose>0 0 0.15 0 0 0</pose><always_on>1</always_on><update_rate>10</update_rate><lidar><scan><horizontal><samples>%d</samples>"
			"<min_angle>-3.1416</min_angle><max_angle>3.1416</max_angle></horizontal><vertical><samples>%d</samples><min_angle>%g</min_angle><max_angle>%g</max_angle></vertical></scan>"
			"<range><min>0.1</min><max>60</max></range></lidar></sensor>"), Name, Rows > 1 ? 900 : 720, Rows, -Tilt, Tilt);
	};
	const auto Simple = [](const TCHAR* Name, const TCHAR* Type, int32 Rate)
	{
		return FString::Printf(TEXT("<sensor name='%s' type='%s'><always_on>1</always_on><update_rate>%d</update_rate></sensor>"), Name, Type, Rate);
	};
	const auto Body = [&](const TCHAR* Type, const TCHAR* Axis)
	{
		At = Up;
		// A name that no link has yet, because the joint has to name it.
		FString Name = TEXT("part");
		for (int32 N = 2; Parts.ContainsByPredicate([&](const TSharedPtr<FPart>& P) { return P->Name == Name; }); ++N) Name = FString::Printf(TEXT("part_%d"), N);
		return FString::Printf(TEXT("<x><link name='%s'><pose relative_to='%s'>0 0 0.3 0 0 0</pose><inertial><mass>0.2</mass><inertia><ixx>0.0004</ixx><iyy>0.0004</iyy><izz>0.0004</izz></inertia></inertial>"
			"<visual name='visual'><geometry><box><size>0.15 0.15 0.15</size></box></geometry><material><ambient>0.8 0.35 0.05 1</ambient><diffuse>0.8 0.35 0.05 1</diffuse></material></visual>"
			"<collision name='collision'><geometry><box><size>0.15 0.15 0.15</size></box></geometry></collision></link>"
			"<joint name='%s_joint' type='%s'><parent>%s</parent><child>%s</child>%s</joint></x>"), *Name, *Link->Name, *Name, Type, *Link->Name, *Name, Axis);
	};
	if (What == TEXT("Box")) Xml = Shape(TEXT("box"), TEXT("<box><size>0.2 0.2 0.2</size></box>"));
	else if (What == TEXT("Cylinder")) Xml = Shape(TEXT("cylinder"), TEXT("<cylinder><radius>0.1</radius><length>0.2</length></cylinder>"));
	else if (What == TEXT("Sphere")) Xml = Shape(TEXT("sphere"), TEXT("<sphere><radius>0.1</radius></sphere>"));
	else if (What == TEXT("Mesh")) Xml = TEXT("<visual name='mesh'><geometry><mesh><uri>model://wooden_crate/meshes/wooden_crate_02.obj</uri></mesh></geometry></visual>");
	else if (What == TEXT("Fixed link")) Xml = Body(TEXT("fixed"), TEXT(""));
	else if (What == TEXT("Turning link")) Xml = Body(TEXT("revolute"), TEXT("<axis><xyz>0 0 1</xyz><limit><lower>-1.57</lower><upper>1.57</upper><effort>20</effort></limit><dynamics><damping>0.05</damping></dynamics></axis>"));
	else if (What == TEXT("Sliding link")) Xml = Body(TEXT("prismatic"), TEXT("<axis><xyz>0 0 1</xyz><limit><lower>0</lower><upper>0.5</upper><effort>50</effort></limit><dynamics><damping>1</damping></dynamics></axis>"));
	else if (What == TEXT("Camera")) Xml = Camera(TEXT("camera"), TEXT("camera"));
	else if (What == TEXT("Depth camera")) Xml = Camera(TEXT("depth_camera"), TEXT("depth_camera"));
	else if (What == TEXT("Colour and depth")) Xml = Camera(TEXT("rgbd_camera"), TEXT("rgbd_camera"));
	else if (What == TEXT("Thermal camera")) Xml = Camera(TEXT("thermal_camera"), TEXT("thermal_camera"));
	else if (What == TEXT("Segmentation")) Xml = Camera(TEXT("segmentation_camera"), TEXT("segmentation_camera"), TEXT("<segmentation_type>semantic</segmentation_type>"));
	else if (What == TEXT("LiDAR 2D")) Xml = Beams(TEXT("lidar_2d"), 1, 0);
	else if (What == TEXT("LiDAR 3D")) Xml = Beams(TEXT("lidar_3d"), 32, 0.4);
	else if (What == TEXT("IMU")) Xml = Simple(TEXT("imu"), TEXT("imu"), 250);
	else if (What == TEXT("GNSS")) Xml = Simple(TEXT("navsat"), TEXT("navsat"), 10);
	else if (What == TEXT("Barometer")) Xml = Simple(TEXT("air_pressure"), TEXT("air_pressure"), 50);
	else if (What == TEXT("Compass")) Xml = Simple(TEXT("magnetometer"), TEXT("magnetometer"), 100);
	else if (What == TEXT("Altimeter")) Xml = Simple(TEXT("altimeter"), TEXT("altimeter"), 50);
	else if (What == TEXT("Airspeed")) Xml = Simple(TEXT("air_speed"), TEXT("air_speed"), 50);
	else if (What == TEXT("Contact"))
	{
		const TSharedPtr<FPart>* Hull = Parts.FindByPredicate([&](const TSharedPtr<FPart>& P) { return P->Kind == TEXT("collision") && Parts.IsValidIndex(P->Parent) && Parts[P->Parent].Get() == Link; });
		if (!Hull) return Say(Link->Name + TEXT(" has no collision that could feel anything; add a shape first"), true);
		Xml = FString::Printf(TEXT("<sensor name='contact' type='contact'><always_on>1</always_on><update_rate>50</update_rate><contact><collision>%s</collision></contact></sensor>"), *(*Hull)->Name);
	}
	else if (What == TEXT("Lamp")) Xml = TEXT("<light name='lamp' type='point'><pose>0 0 0.3 0 0 0</pose><diffuse>1 0.9 0.75 1</diffuse><intensity>1</intensity><attenuation><range>15</range></attenuation></light>");
	else if (What == TEXT("Headlight")) Xml = TEXT("<light name='headlight' type='spot'><pose>0.2 0 0.1 0 0 0</pose><cast_shadows>true</cast_shadows><diffuse>1 1 1 1</diffuse><intensity>4</intensity><direction>1 0 -0.1</direction>"
		"<attenuation><range>40</range></attenuation><spot><inner_angle>0.4</inner_angle><outer_angle>0.9</outer_angle><falloff>1</falloff></spot></light>");
	else
	{
		At = Up;
		const auto Plugin = [](const TCHAR* File, const TCHAR* Name, const FString& Inside) { return FString::Printf(TEXT("<plugin filename='gz-sim-%s-system' name='gz::sim::systems::%s'>%s</plugin>"), File, Name, *Inside); };
		if (What == TEXT("Joint controller"))
		{
			if (!Joint) return Say(TEXT("There is no joint that could be moved; add a turning or a sliding link first"), true);
			Xml = Plugin(TEXT("joint-position-controller"), TEXT("JointPositionController"), TEXT("<joint_name>") + Joint->Name + TEXT("</joint_name><p_gain>20</p_gain><i_gain>0.1</i_gain><d_gain>2</d_gain><cmd_max>50</cmd_max><cmd_min>-50</cmd_min>"));
		}
		else if (What == TEXT("Joint states")) Xml = Plugin(TEXT("joint-state-publisher"), TEXT("JointStatePublisher"), TEXT("<update_rate>50</update_rate>"));
		else if (What == TEXT("Odometry")) Xml = Plugin(TEXT("odometry-publisher"), TEXT("OdometryPublisher"), TEXT("<odom_publish_frequency>50</odom_publish_frequency><dimensions>3</dimensions>"));
		else if (What == TEXT("Velocity control")) Xml = Plugin(TEXT("velocity-control"), TEXT("VelocityControl"), TEXT(""));
		else if (What == TEXT("Wheels, left and right"))
		{
			TArray<FString> Turning;
			for (const TSharedPtr<FPart>& P : Parts)
				if (P->Kind == TEXT("joint") && (P->Detail == TEXT("revolute") || P->Detail == TEXT("continuous"))) Turning.Add(P->Name);
			if (Turning.Num() < 2) return Say(TEXT("It needs two joints that turn, one on each side"), true);
			Xml = Plugin(TEXT("diff-drive"), TEXT("DiffDrive"), FString::Printf(TEXT("<left_joint>%s</left_joint><right_joint>%s</right_joint><wheel_separation>0.4</wheel_separation><wheel_radius>0.1</wheel_radius>"), *Turning[0], *Turning[1]));
		}
	}
	const FKeptList Old = Keep();
	Old->RemoveAll([&](const FKept& K) { return K.Name != Model; });
	Xml.RemoveFromStart(TEXT("<x>")), Xml.RemoveFromEnd(TEXT("</x>"));
	Rewrite(Old, [At, Xml](const FRobosimApi& Api, const char* Sdf, char (&Error)[512])
	{
		const FTCHARToUTF8 Where(*At), Piece(*Xml);
		TArray<char> Out;
		Out.SetNumZeroed(Api.rs_add_part(Sdf, Where.Get(), Piece.Get(), nullptr, 0, Error, sizeof Error) + 1);
		if (Out.Num() > 1) Api.rs_add_part(Sdf, Where.Get(), Piece.Get(), Out.GetData(), Out.Num(), Error, sizeof Error);
		return Out;
	}, TEXT("Added ") + What + TEXT(" to"), [this, Model] { OpenSettings(Model); });
}

void FRobosimEditor::RemovePart()
{
	const FPart* P = ChosenPart();
	const FKeptList Old = Keep();
	Old->RemoveAll([&](const FKept& K) { return K.Name != SettingsOf; });
	if (!P || Old->IsEmpty()) return;
	const FString At = P->Path, Model = SettingsOf;
	Part.Reset();
	Rewrite(Old, [At](const FRobosimApi& Api, const char* Sdf, char (&Error)[512])
	{
		const FTCHARToUTF8 Where(*At);
		TArray<char> Out;
		Out.SetNumZeroed(Api.rs_remove_part(Sdf, Where.Get(), nullptr, 0, Error, sizeof Error) + 1);
		if (Out.Num() > 1) Api.rs_remove_part(Sdf, Where.Get(), Out.GetData(), Out.Num(), Error, sizeof Error);
		return Out;
	}, TEXT("Took ") + P->Name + TEXT(" from"), [this, Model] { OpenSettings(Model); });
}

void FRobosimEditor::CopyPart()
{
	const FPart* P = ChosenPart();
	const FKeptList Old = Keep();
	Old->RemoveAll([&](const FKept& K) { return K.Name != SettingsOf; });
	if (!P || Old->IsEmpty()) return;
	const FString At = P->Path, Up = Parts.IsValidIndex(P->Parent) ? Parts[P->Parent]->Path : FString(), Model = SettingsOf;
	Rewrite(Old, [At, Up](const FRobosimApi& Api, const char* Sdf, char (&Error)[512])
	{
		const FTCHARToUTF8 Where(*At), Into(*Up);
		TArray<char> Piece, Out;
		Piece.SetNumZeroed(Api.rs_part_sdf(Sdf, Where.Get(), nullptr, 0, Error, sizeof Error) + 1);
		if (Piece.Num() < 2) return Out;
		Api.rs_part_sdf(Sdf, Where.Get(), Piece.GetData(), Piece.Num(), Error, sizeof Error);
		Out.SetNumZeroed(Api.rs_add_part(Sdf, Into.Get(), Piece.GetData(), nullptr, 0, Error, sizeof Error) + 1);
		if (Out.Num() > 1) Api.rs_add_part(Sdf, Into.Get(), Piece.GetData(), Out.GetData(), Out.Num(), Error, sizeof Error);
		return Out;
	}, TEXT("Copied ") + P->Name + TEXT(" of"), [this, Model] { OpenSettings(Model); });
}

void FRobosimEditor::SaveModel(const FString& Wanted)
{
	FString Name;
	for (const TCHAR C : Wanted.TrimStartAndEnd()) Name += FChar::IsAlnum(C) && C < 128 ? C : TCHAR('_');
	const FKeptList Kept = Keep();
	Kept->RemoveAll([&](const FKept& K) { return K.Name != SettingsOf; });
	if (Name.IsEmpty() || Kept->IsEmpty()) return;
	Edit([Kept](const FRobosimApi& Api, rs_world* W) { return ReadTexts(Api, W, *Kept); }, [this, Kept, Name, Title = Wanted.TrimStartAndEnd()]
	{
		const FString Folder = RobosimUi::UserFolder() / TEXT("models") / Name;
		const FString Config = FString::Printf(TEXT("<?xml version=\"1.0\"?>\n<model><name>%s</name><version>1.0</version><sdf version=\"1.9\">model.sdf</sdf></model>\n"), *Name);
		const auto Utf8 = FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM;
		const bool bThere = FPaths::FileExists(Folder / TEXT("model.sdf"));
		if (!FFileHelper::SaveStringToFile((*Kept)[0].Sdf, *(Folder / TEXT("model.sdf")), Utf8) || !FFileHelper::SaveStringToFile(Config, *(Folder / TEXT("model.config")), Utf8))
			return Say(TEXT("Cannot write ") + Folder, true);
		if (!bThere)
		{
			const TSharedRef<FAsset> A = MakeShared<FAsset>(FAsset{Name, TEXT("My models"), Folder / TEXT("model.sdf"), Title});
			const TSharedPtr<FAsset> From = AssetOf(SettingsOf);
			if (From) A->Picture = From->Picture;
			int32 At = Assets.IndexOfByPredicate([](const TSharedPtr<FAsset>& O) { return O->Group == TEXT("My models"); });
			if (At == INDEX_NONE) At = Assets.IndexOfByPredicate([](const TSharedPtr<FAsset>& O) { return O->Group == TEXT("Shapes"); });
			Assets.Insert(A, FMath::Max(At, 0));
		}
		Say(TEXT("Saved ") + Folder + TEXT("; it is in the library under My models"));
	});
}
