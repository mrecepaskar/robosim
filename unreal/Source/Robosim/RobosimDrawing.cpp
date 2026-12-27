// What is drawn with the mouse, on the map or in the picture: missions of vehicles that fly, and walls with doors and windows. And what agents do here.
#include "RobosimEditor.h"

#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RobosimStyle.h"

using RobosimUi::ParseWords;

namespace
{
	/** How far a point is beside a line, and how far along it from 0 to 1. */
	double Beside(const FVector2D& P, const FVector2D& A, const FVector2D& B, double& Along)
	{
		const FVector2D Way = B - A;
		Along = FMath::Clamp(Way.SizeSquared() > 0 ? ((P - A) | Way) / Way.SizeSquared() : 0.0, 0.0, 1.0);
		return FVector2D::Distance(P, A + Way * Along);
	}
	double Step(double Height) { return Height < 20 ? 1 : Height < 100 ? 5 : 10; }

	/** Everything after "NAME =" in a line of a scenario, or nothing. */
	bool ValueOf(const FString& Line, const TCHAR* Name, FString& Out)
	{
		FString Key;
		if (!Line.Split(TEXT("="), &Key, &Out) || Key.TrimStartAndEnd() != Name) return false;
		Out.TrimStartAndEndInline();
		return true;
	}
	/** A text the core makes: asked for its length first. */
	template <typename F> TArray<char> Made(F&& Ask)
	{
		TArray<char> Out;
		Out.SetNumZeroed(Ask(nullptr, 0) + 1);
		if (Out.Num() > 1) Ask(Out.GetData(), Out.Num());
		return Out;
	}
}

// Missions

void FRobosimEditor::PlanMission()
{
	PlanHeld = INDEX_NONE;
	if (!Planning.IsEmpty()) return Planning.Reset();
	const auto Asset = AssetOf(Selected);
	if (Selected.IsEmpty() || (!FlightOf(Selected) && !(Asset && Asset->bFlies))) return Say(TEXT("Select a vehicle that flies first"), true);
	bMeasuring = bFlyTo = false, Drawing = EDraw::None, Routing.Reset();
	Planning = Selected;
	if (FPlan& Plan = Plans.FindOrAdd(Planning); Plan.Stops.Num()) PlanHeight = Plan.Stops.Last().Height();
	else PlanHeight = Asset && Asset->bWings ? 60 : 10;
	Say(TEXT("Click where it shall fly, on the map or in the picture. Drag moves a point, the wheel over it changes its height, a right click removes it"));
}

int32 FRobosimEditor::PlanAt(FToScreen ToScreen, const FVector2D& Mouse) const
{
	const FPlan* Plan = Planning.IsEmpty() ? nullptr : Plans.Find(Planning);
	int32 Best = INDEX_NONE;
	double Least = 13;
	FVector2D P;
	for (int32 I = 0; Plan && I < Plan->Stops.Num(); ++I)
		if (ToScreen(Plan->Stops[I].At, P) && FVector2D::Distance(P, Mouse) < Least) Least = FVector2D::Distance(P, Mouse), Best = I;
	return Best;
}

void FRobosimEditor::PlanPress(FToScreen ToScreen, const FVector2D& Mouse, const FVector& Ground)
{
	FPlan* Plan = PlanNow();
	if (!Plan) return;
	if (PlanHeld = PlanAt(ToScreen, Mouse); PlanHeld != INDEX_NONE) return;
	FVector2D A, B;
	double Along = 0;
	for (int32 I = 1; I < Plan->Stops.Num(); ++I)
		if (ToScreen(Plan->Stops[I - 1].At, A) && ToScreen(Plan->Stops[I].At, B) && Beside(Mouse, A, B, Along) < 6)
		{
			// On the way there already: it stays as it is until the new point is moved.
			const FStop &From = Plan->Stops[I - 1], &To = Plan->Stops[I];
			Plan->Stops.Insert(FStop{FMath::Lerp(From.At, To.At, Along), FMath::Lerp(From.Ground, To.Ground, Along)}, I);
			PlanHeld = I;
			return;
		}
	if (Plan->Stops.Num() >= 200) return Say(TEXT("A mission has 200 points at most"), true);
	PlanHeld = Plan->Stops.Add(FStop{FVector(Ground.X, Ground.Y, Ground.Z + PlanHeight * 100), Ground.Z});
}

void FRobosimEditor::PlanMove(const FVector& To)
{
	FPlan* Plan = PlanNow();
	if (!Plan || !Plan->Stops.IsValidIndex(PlanHeld)) return;
	FStop& S = Plan->Stops[PlanHeld];
	const double Height = S.Height();
	ARobosimWorld::FHit Hit;
	if (Robots->Raycast(FVector(To.X, To.Y, FMath::Max(S.At.Z, S.Ground) + 20000), FVector::DownVector, Hit)) S.Ground = Hit.Point.Z;
	S.At = FVector(To.X, To.Y, S.Ground + Height * 100); // as high above the ground as before
}

void FRobosimEditor::PlanRaise(int32 Stop, double Steps)
{
	const auto Raised = [Steps](double Height) { return FMath::Clamp(FMath::RoundToDouble(Height + Steps * Step(Steps < 0 ? Height - 0.5 : Height)), 1.0, 1000.0); };
	FPlan* Plan = PlanNow();
	if (!Plan || !Plan->Stops.IsValidIndex(Stop)) PlanHeight = Raised(PlanHeight);
	else
	{
		FStop& S = Plan->Stops[Stop];
		PlanHeight = Raised(S.Height());
		S.At.Z = S.Ground + PlanHeight * 100;
	}
}

void FRobosimEditor::PlanRemove(int32 Stop)
{
	PlanHeld = INDEX_NONE;
	if (FPlan* Plan = PlanNow(); Plan && Plan->Stops.IsValidIndex(Stop)) Plan->Stops.RemoveAt(Stop);
}

double FRobosimEditor::PlanLength(const FPlan& Plan)
{
	double Long = 0;
	for (int32 I = 1; I < Plan.Stops.Num(); ++I) Long += FVector::Dist(Plan.Stops[I - 1].At, Plan.Stops[I].At) / 100;
	return Long;
}

namespace
{
	FString PointsOf(const FRobosimEditor::FPlan& Plan)
	{
		FString Out;
		for (const auto& S : Plan.Stops) Out += FString::Printf(TEXT("%s[%.2f,%.2f,%.2f]"), Out.IsEmpty() ? TEXT("") : TEXT(","), S.At.X / 100, -S.At.Y / 100, S.At.Z / 100);
		return TEXT("[") + Out + TEXT("]");
	}
	FString MissionOf(const FRobosimEditor::FPlan& Plan)
	{
		FString Words = TEXT("fly_mission \"points=") + PointsOf(Plan) + TEXT("\"");
		if (Plan.Speed > 0) Words += FString::Printf(TEXT(" speed=%g"), Plan.Speed);
		return Words + (Plan.bLand ? TEXT("") : TEXT(" land=false"));
	}
}

void FRobosimEditor::FlyPlans(bool bAll)
{
	const FPlan* Own = Plans.Find(Selected);
	const FFlight* F = FlightOf(Selected);
	if (!Own || Own->Stops.IsEmpty()) return Say(TEXT("Its mission has no points yet: click where it shall fly"), true);
	if (!F || !F->bReady) return Say(F ? TEXT("PX4 is not ready yet") : TEXT("Start PX4 for it first, with the button on the right"), true);
	int32 Count = 1;
	for (const auto& [Name, Plan] : Plans)
	{
		const FFlight* Other = FlightOf(Name);
		if (!bAll || Name == Selected || Plan.Stops.IsEmpty() || !Other || !Other->bReady) continue;
		// Each by a program of its own; what they say is not waited for.
		FPlatformMisc::SetEnvironmentVar(TEXT("ROBOSIM_VEHICLE"), *Name);
		FProcHandle One = FPlatformProcess::CreateProc(TEXT("/usr/bin/env"), *(TEXT("-u PYTHONHOME \"") + Launcher + TEXT("\" do ") + MissionOf(Plan)), true, true, true, nullptr, 0, nullptr, nullptr);
		if (One.IsValid()) ++Count;
	}
	Do(MissionOf(*Own), Count > 1 ? FString::Printf(TEXT("%d missions"), Count) : FString::Printf(TEXT("Mission of %d points, %.0f m"), Own->Stops.Num(), PlanLength(*Own)));
}

FString FRobosimEditor::PlanFile() const
{
	return RobosimUi::UserFolder() / TEXT("missions") / FPaths::GetBaseFilename(Robots->GetWorldFile()) + TEXT(".toml");
}

void FRobosimEditor::SavePlans()
{
	const FString World = Robots->GetWorldFile(), File = PlanFile();
	const bool bOurs = FPaths::IsUnderDirectory(World, FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("../worlds")));
	FString Out = FString::Printf(TEXT("# Drawn in the window of robosim. Flown and judged by: robosim test %s\nname = \"%s\"\nworld = \"%s\"\n"), *File, *FPaths::GetBaseFilename(World), bOurs ? *FPaths::GetBaseFilename(World) : *World);
	int32 Count = 0;
	for (const auto& [Name, Plan] : Plans)
	{
		const FFlight* F = FlightOf(Name);
		const auto Asset = AssetOf(Name);
		FTransform At;
		if (Plan.Stops.IsEmpty() || !Pose(Name, At) || (!F && !Asset)) continue;
		// Where it stands; from the air it would fall, so there on the ground.
		FVector Place = At.GetLocation();
		ARobosimWorld::FHit Hit;
		const double Foot = Robots->ModelBox(Name).IsValid ? Robots->ModelBox(Name).Min.Z : 0;
		if (Robots->Raycast(Place + FVector(0, 0, Foot - 1), FVector::DownVector, Hit) && Hit.Model != Name && Place.Z + Foot - Hit.Point.Z > 20) Place.Z = Hit.Point.Z - Foot + 3;
		Out += FString::Printf(TEXT("\n[[vehicle]]\nname = \"%s\"\ntype = \"%s\"\nat = [%.2f, %.2f, %.3f, 0, 0, %.1f]\npoints = %s\n"), *Name, F ? *F->Vehicle : *Asset->Name, Place.X / 100, -Place.Y / 100, Place.Z / 100,
			0 - At.Rotator().Yaw, *PointsOf(Plan));
		if (Plan.Speed > 0) Out += FString::Printf(TEXT("speed = %.1f\n"), Plan.Speed);
		if (!Plan.bLand) Out += TEXT("land = false\n");
		++Count;
	}
	if (!Count) return Say(TEXT("There is no mission to save yet"), true);
	Out += TEXT("\n[[case]]\nname = \"calm\"\n\n[[case]]\nname = \"wind\"\nwind = {speed = 5, direction = 220, gust = 3}\n");
	if (FFileHelper::SaveStringToFile(Out, *File, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) Say(TEXT("Saved. It can fly by itself, in calm air and in wind: robosim test ") + File);
	else Say(TEXT("Cannot write ") + File, true);
}

void FRobosimEditor::LoadPlans()
{
	TArray<FString> Lines;
	if (!FFileHelper::LoadFileToStringArray(Lines, *PlanFile())) return Say(TEXT("There is no ") + PlanFile() + TEXT(" yet"), true);
	struct FRead { FString Name, Type; FPlan Plan; };
	TArray<FRead> All;
	for (const FString& Raw : Lines)
	{
		const FString Line = Raw.TrimStartAndEnd();
		FString V;
		if (Line.StartsWith(TEXT("["))) { if (Line == TEXT("[[vehicle]]")) All.AddDefaulted(); else if (All.Num()) break; continue; }
		if (All.IsEmpty()) continue;
		FRead& R = All.Last();
		if (ValueOf(Line, TEXT("name"), V)) R.Name = V.TrimQuotes();
		else if (ValueOf(Line, TEXT("type"), V)) R.Type = V.TrimQuotes();
		else if (ValueOf(Line, TEXT("speed"), V)) R.Plan.Speed = FCString::Atod(*V);
		else if (ValueOf(Line, TEXT("land"), V)) R.Plan.bLand = V != TEXT("false");
		else if (ValueOf(Line, TEXT("points"), V))
		{
			TArray<FString> N;
			V.Replace(TEXT("["), TEXT(" ")).Replace(TEXT("]"), TEXT(" ")).Replace(TEXT(","), TEXT(" ")).ParseIntoArrayWS(N);
			for (int32 I = 0; I + 2 < N.Num(); I += 3)
			{
				FStop S{FVector(FCString::Atod(*N[I]), -FCString::Atod(*N[I + 1]), FCString::Atod(*N[I + 2])) * 100};
				ARobosimWorld::FHit Hit;
				if (Robots->Raycast(S.At, FVector::DownVector, Hit)) S.Ground = Hit.Point.Z;
				R.Plan.Stops.Add(S);
			}
		}
	}
	int32 Count = 0;
	for (const FRead& R : All)
	{
		// By its name; the only one of the file also for the one that is selected.
		const FString Who = Robots->ModelNames().Contains(R.Name) ? R.Name : All.Num() == 1 ? Selected : FString();
		if (!Who.IsEmpty() && R.Plan.Stops.Num()) Plans.Add(Who, R.Plan), ++Count;
	}
	PlanHeld = INDEX_NONE;
	Say(Count ? FString::Printf(TEXT("%d missions from %s"), Count, *PlanFile()) : FString(TEXT("Its vehicles are not in this world")), !Count);
}

// Walls

void FRobosimEditor::Draw(EDraw What)
{
	const EDraw Last = Drawing;
	Corners.Reset(), Aim.Reset();
	Drawing = Last == What ? EDraw::None : What;
	if (Drawing == EDraw::None) return;
	bMeasuring = bFlyTo = false, Planning.Reset(), Routing.Reset(), Drawn.Reset();
	Say(Drawing == EDraw::Walls ? TEXT("Click the corners. The first one again closes the room, Enter or a right click ends an open wall, Backspace takes one back")
		: Drawing == EDraw::Door ? TEXT("Click on a wall where the door shall be; on a door again takes it away") : TEXT("Click on a wall where the window shall be; on a window again takes it away"));
}

FVector FRobosimEditor::Straight(const FVector& Point) const
{
	if (Corners.IsEmpty()) return Point;
	const FVector Last = Corners.Last(), Way = Point - Last;
	const double Long = Way.Size2D();
	if (Long < 1) return FVector(Point.X, Point.Y, Last.Z);
	// Right angles are counted from the first wall, or from the world's axes.
	const FVector Base = Corners.Num() > 1 ? Corners[1] - Corners[0] : FVector(1, 0, 0);
	const double Zero = FMath::Atan2(Base.Y, Base.X), Angle = FMath::Atan2(Way.Y, Way.X) - Zero, Right = FMath::GridSnap(Angle, UE_DOUBLE_HALF_PI);
	const bool bRight = FMath::Abs(Angle - Right) < FMath::DegreesToRadians(7);
	const double Turn = Zero + (bRight ? Right : Angle);
	const FVector Along(FMath::Cos(Turn), FMath::Sin(Turn), 0);
	double Length = FMath::Max(FMath::GridSnap(Long, 10.0), 10.0);
	// As far as the first corner, so that the last wall meets it at a right angle.
	if (const double Level = (Corners[0] - Last) | Along; bRight && Corners.Num() > 1 && FMath::Abs(Level - Long) < 30 && Level > 10) Length = Level;
	FVector Out = Last + Along * Length;
	Out.Z = Last.Z;
	return Out;
}

void FRobosimEditor::DrawAt(const FVector& Point, bool bFirstAgain)
{
	if (bFirstAgain) return EndWalls(true);
	if (Corners.Num() && FVector::Dist2D(Corners.Last(), Point) < 5) return;
	Corners.Add(Point);
}

void FRobosimEditor::EndWalls(bool bClosed)
{
	const TArray<FVector> Points = Corners;
	Drawing = EDraw::None, Corners.Reset(), Aim.Reset();
	if (Points.Num() < (bClosed ? 3 : 2)) return;
	FString List;
	for (const FVector& P : Points) List += FString::Printf(TEXT("%s%.3f,%.3f"), List.IsEmpty() ? TEXT("") : TEXT(" "), P.X / 100, -P.Y / 100);
	const FTCHARToUTF8 Words(*FString::Printf(TEXT("name=%s points=\"%s\" closed=%s height=%g z=%.3f"), bClosed ? TEXT("room") : TEXT("wall"), *List, bClosed ? TEXT("yes") : TEXT("no"), WallHeight, Points[0].Z / 100));
	char Error[512] = "";
	const TArray<char> Sdf = Made([&](char* Out, size_t Size) { return Robots->GetApi().rs_walls_sdf(Words.Get(), Out, Size, Error, sizeof Error); });
	if (Sdf.Num() < 2) return Say(UTF8_TO_TCHAR(Error), true);
	const FKeptList One = MakeShared<TArray<FKept>, ESPMode::ThreadSafe>();
	One->Add({FString(), UTF8_TO_TCHAR(Sdf.GetData()), FTransform(Points[0])});
	Spawn(One, [this, One]
	{
		Did(TEXT("Built ") + (*One)[0].Name, [this, One] { Remove(One); }, [this, One] { Spawn(One); });
		Drawing = EDraw::Door; // what mostly comes next
		Say(TEXT("Built ") + (*One)[0].Name + TEXT(". Click on a wall where a door shall be, or choose Window; Esc ends"));
	});
}

void FRobosimEditor::ReadWalls(const FString& Model)
{
	const FKeptList One = MakeShared<TArray<FKept>, ESPMode::ThreadSafe>();
	One->Add({Model});
	Edit([One](const FRobosimApi& Api, rs_world* W)
	{
		const FString Unread = ReadTexts(Api, W, *One);
		if (!Unread.IsEmpty()) return Unread;
		const FTCHARToUTF8 Sdf(*(*One)[0].Sdf);
		(*One)[0].Sdf = UTF8_TO_TCHAR(Made([&](char* Out, size_t Size) { return Api.rs_walls_words(Sdf.Get(), Out, Size); }).GetData());
		return FString();
	}, [this, One] { WallsRead = (*One)[0].Name + TEXT(" ") + (*One)[0].Sdf; });
}

void FRobosimEditor::Cut(const FVector& Point)
{
	FTransform At;
	if (!Pose(Selected, At) || Drawing == EDraw::None || Drawing == EDraw::Walls) return;
	const FVector Local = At.InverseTransformPosition(Point) / 100;
	const bool bDoor = Drawing == EDraw::Door;
	Others.Reset();
	Rewrite(Keep(), [Here = FVector2D(Local.X, -Local.Y), bDoor, Width = OpeningWidth[bDoor ? 0 : 1]](const FRobosimApi& Api, const char* Sdf, char (&Error)[512])
	{
		const TArray<char> Said = Made([&](char* Out, size_t Size) { return Api.rs_walls_words(Sdf, Out, Size); });
		TArray<FVector2D> Points;
		TArray<FString> Openings;
		FString Rest;
		bool bClosed = false;
		double Height = 2.6;
		for (const auto& [K, V] : ParseWords(UTF8_TO_TCHAR(Said.GetData())))
		{
			if (K == TEXT("openings")) V.ParseIntoArrayWS(Openings);
			else Rest += K + TEXT("=\"") + V + TEXT("\" ");
			if (K == TEXT("closed")) bClosed = V == TEXT("yes") || V == TEXT("true") || V == TEXT("1");
			if (K == TEXT("height")) Height = FCString::Atod(*V);
			if (K != TEXT("points")) continue;
			TArray<FString> All;
			V.ParseIntoArrayWS(All);
			for (const FString& P : All)
				if (FString X, Y; P.Split(TEXT(","), &X, &Y)) Points.Emplace(FCString::Atod(*X), FCString::Atod(*Y));
		}
		if (Points.Num() < 2) { FCStringAnsi::Strncpy(Error, "these are no walls that were drawn here", sizeof Error); return TArray<char>(); }
		// The nearest wall, from corner to corner as the core counts them.
		int32 Wall = 0;
		double Least = 1e9, Far = 0, Long = 0;
		for (int32 I = 0; I < Points.Num() - (bClosed ? 0 : 1); ++I)
		{
			const FVector2D A = Points[I] - Points[0], B = Points[(I + 1) % Points.Num()] - Points[0];
			double Along = 0;
			if (const double Off = Beside(Here, A, B, Along); Off < Least) Least = Off, Wall = I, Long = FVector2D::Distance(A, B), Far = Along * Long;
		}
		const int32 There = Openings.IndexOfByPredicate([&](const FString& One)
		{
			TArray<FString> N;
			One.ParseIntoArray(N, TEXT(":"));
			return N.Num() == 5 && FCString::Atoi(*N[0]) == Wall && FMath::Abs(FCString::Atod(*N[1]) - Far) < FCString::Atod(*N[2]) / 2;
		});
		if (There != INDEX_NONE) Openings.RemoveAt(There);
		else
		{
			const double Top = FMath::Min(bDoor ? 2.05 : 2.1, Height - 0.05), Half = FMath::Min(Width, Long - 0.2) / 2;
			Far = FMath::Clamp(FMath::GridSnap(Far, 0.05), Half + 0.1, FMath::Max(Long - Half - 0.1, Half + 0.1));
			Openings.Add(FString::Printf(TEXT("%d:%.3f:%.3f:%.3f:%.3f"), Wall, Far, Half * 2, bDoor ? 0.0 : FMath::Min(0.9, Top * 0.45), Top));
		}
		if (Openings.Num()) Rest += TEXT("openings=\"") + FString::Join(Openings, TEXT(" ")) + TEXT("\"");
		const FTCHARToUTF8 Words(*Rest);
		return Made([&](char* Out, size_t Size) { return Api.rs_walls_sdf(Words.Get(), Out, Size, Error, sizeof Error); });
	}, bDoor ? TEXT("Door in") : TEXT("Window in"));
}

// Agents

void FRobosimEditor::ReadAgent()
{
	const FString Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_SESSION"));
	Agent.Reset();
	if (Folder.IsEmpty()) return;
	bAgentStopped = FPaths::FileExists(Folder / TEXT("agent.stop"));
	TArray<FString> Files;
	IFileManager::Get().FindFiles(Files, *(Folder / TEXT("agent.*")), true, false);
	for (const FString& File : Files)
	{
		// One that has ended does nothing any more.
		const FString Pid = FPaths::GetExtension(File);
		TArray<FString> Lines;
		if (!Pid.IsNumeric() || !IFileManager::Get().DirectoryExists(*(TEXT("/proc/") + Pid)) || !FFileHelper::LoadFileToStringArray(Lines, *(Folder / File))) continue;
		for (const FString& Line : Lines)
		{
			TArray<FString> W;
			if (Line.ParseIntoArray(W, TEXT("\t"), false) >= 5) Agent.Add({W[0], W[1], W[2], W[3], W[4]});
		}
	}
	Agent.StableSort([](const FAgentCall& A, const FAgentCall& B) { return A.Time < B.Time; });
	if (Agent.Num() > 6) Agent.RemoveAt(0, Agent.Num() - 6);
}

void FRobosimEditor::StopAgent(bool bStop)
{
	const FString Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_SESSION"));
	if (Folder.IsEmpty()) return;
	const FString File = Folder / TEXT("agent.stop");
	if (bStop ? !FFileHelper::SaveStringToFile(FString(TEXT("stop\n")), *File) : !IFileManager::Get().Delete(*File)) return Say(TEXT("Cannot change ") + File, true);
	bAgentStopped = bStop;
	Say(bStop ? TEXT("The agent stops; vehicles that it flew stay where they are") : TEXT("The agent may go on"));
}
