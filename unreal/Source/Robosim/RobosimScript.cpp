#include "RobosimScript.h"

#include "Framework/Application/SlateApplication.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "Engine/World.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RobosimEditor.h"
#include "RobosimEditorUi.h"
#include "UnrealClient.h"
#include "Widgets/Text/STextBlock.h"

FRobosimScript::FRobosimScript(FRobosimEditor& InEditor, const FString& File) : Editor(InEditor)
{
	if (!FFileHelper::LoadFileToStringArray(Lines, *File)) Fail(TEXT("cannot read ") + File);
}

void FRobosimScript::Fail(const FString& Why)
{
	++Failures;
	ROBOSIM_LOG(Error, TEXT("Script: line %d: %s"), Next + 1, *Why);
}

void FRobosimScript::Tick(float DeltaSeconds)
{
	if (bOver) return;
	const FRobosimRunner* Runner = Editor.World() ? Editor.World()->GetRunner() : nullptr;
	if (!Runner || (!Runner->World() && !Runner->HasFailed()) || Editor.World()->ModelNames().IsEmpty()) return; // still opening
	if (Steps.Num())
	{
		if ((Rest -= DeltaSeconds) > 0) return;
		TFunction<void()> Step = MoveTemp(Steps[0]);
		Steps.RemoveAt(0);
		Step();
		return;
	}
	if ((Wait -= DeltaSeconds) > 0) return;
	if (Next >= Lines.Num())
	{
		bOver = true;
		ROBOSIM_LOG(Display, TEXT("Script: %s, %d checks, %d failures"), Failures ? TEXT("FAIL") : TEXT("PASS"), Checks, Failures);
		FPlatformMisc::RequestExit(false);
		return;
	}
	const FString Line = Lines[Next].TrimStartAndEnd();
	if (Line.IsEmpty() || Line.StartsWith(TEXT("#")) || Run(Line))
	{
		if (!Line.IsEmpty() && !Line.StartsWith(TEXT("#"))) ROBOSIM_LOG(Display, TEXT("Script: %s"), *Line);
		++Next;
		Patience = 0;
	}
	else if ((Patience += DeltaSeconds) > 5)
	{
		FTransform At;
		TArray<FString> Words;
		Line.ParseIntoArrayWS(Words);
		if (Words.Num() > 2 && Editor.Pose(Words[2], At)) Fail(Line + TEXT(", but it is at ") + FString::Printf(TEXT("%.3f %.3f %.3f, yaw %.2f"),
			At.GetLocation().X / 100, -At.GetLocation().Y / 100, At.GetLocation().Z / 100, -At.Rotator().Yaw));
		else Fail(Line + TEXT(", selected: ") + Editor.Selected);
		++Next;
		Patience = 0;
	}
}

bool FRobosimScript::ToScreen(const FVector& Point, FVector2D& Out) const
{
	FVector2D At;
	if (!Editor.Project(Point, At)) return false;
	const FGeometry& G = Editor.Widget->GetTickSpaceGeometry();
	Out = FVector2D(G.LocalToAbsolute(At * FVector2D(G.GetLocalSize())));
	return At.X > 0 && At.X < 1 && At.Y > 0 && At.Y < 1;
}

TSharedPtr<SWidget> FRobosimScript::Find(const FString& What) const
{
	TFunction<TSharedPtr<SWidget>(const TSharedRef<SWidget>&)> Search = [&](const TSharedRef<SWidget>& W) -> TSharedPtr<SWidget>
	{
		if (!W->GetVisibility().IsVisible()) return nullptr;
		if (What[0] == '@' ? W->GetTag() == FName(*What.Mid(1)) || (!W->GetTag().IsNone() && W->GetTag().ToString().Replace(TEXT(" "), TEXT("_")) == What.Mid(1))
			: W->GetTypeAsString() == TEXT("STextBlock") && StaticCastSharedRef<STextBlock>(W)->GetText().ToString().Equals(What)) return W;
		// Last drawn first: a dialog lies over the rest.
		FChildren* Children = W->GetChildren();
		for (int32 I = Children->Num() - 1; I >= 0; --I)
			if (const TSharedPtr<SWidget> Found = Search(Children->GetChildAt(I))) return Found;
		return nullptr;
	};
	const TSharedPtr<SWidget> Found = Search(Editor.Widget.ToSharedRef());
	// Buttons with an icon show no text; their name is their tag.
	return Found || What[0] == '@' ? Found : Find(TEXT("@") + What);
}

void FRobosimScript::MouseTo(const FVector2D& Screen)
{
	const FVector2D Last = Mouse;
	Mouse = Screen;
	FSlateApplication::Get().SetCursorPos(Screen); // Slate repeats this position by itself between events
	FSlateApplication::Get().ProcessMouseMoveEvent(FPointerEvent(0u, 0u, Screen, Last, Down, EKeys::Invalid, 0.f, FModifierKeysState()));
}

void FRobosimScript::Button(const FKey& Key, bool bDown)
{
	if (bDown) Down.Add(Key);
	else Down.Remove(Key);
	const FPointerEvent Event(0u, 0u, Mouse, Mouse, Down, Key, 0.f, FModifierKeysState(bShiftHeld, false, bCtrlHeld, false, false, false, false, false, false));
	if (bDown) FSlateApplication::Get().ProcessMouseButtonDownEvent(nullptr, Event);
	else FSlateApplication::Get().ProcessMouseButtonUpEvent(Event);
}

void FRobosimScript::ClickAt(const FVector2D& Screen)
{
	Queue([=, this] { MouseTo(Screen); });
	Queue([this] { Button(EKeys::LeftMouseButton, true); });
	Queue([this] { Button(EKeys::LeftMouseButton, false); });
	Queue([] {});
}

void FRobosimScript::DragPath(const FVector2D& From, const FVector2D& To, const FKey& Key)
{
	Queue([=, this] { MouseTo(From); });
	Queue([this, Key] { Button(Key, true); });
	for (int32 I = 1; I <= 40; ++I) Queue([=, this] { MouseTo(FMath::Lerp(From, To, I / 40.0)); });
	Queue([this, Key] { Button(Key, false); });
	Queue([] {});
}

bool FRobosimScript::Run(const FString& Line)
{
	TArray<FString> W;
	Line.ParseIntoArrayWS(W);
	const FString Tail = Line.Mid(W[0].Len()).TrimStart();
	auto N = [&](int32 I) { return W.IsValidIndex(I) ? FCString::Atod(*W[I]) : 0; };
	auto Ground = [&](int32 I) { return FVector(N(I) * 100, -N(I + 1) * 100, 0); };
	FSlateApplication& Slate = FSlateApplication::Get();
	FVector2D At;

	if (W[0] == TEXT("wait")) Wait = N(1);
	else if (W[0] == TEXT("click"))
	{
		const TSharedPtr<SWidget> Target = Find(Tail);
		if (!Target) return false;
		const FGeometry& G = Target->GetTickSpaceGeometry();
		ClickAt(FVector2D(G.LocalToAbsolute(FVector2D(G.GetLocalSize()) / 2)));
	}
	else if (W[0] == TEXT("model"))
	{
		FTransform Pose;
		if (!Editor.Pose(Tail, Pose) || !ToScreen(Pose.TransformPosition(Editor.World()->ModelBox(Tail).GetCenter()), At)) return false;
		ClickAt(At);
	}
	else if (W[0] == TEXT("addmodel")) // a click with Ctrl
	{
		FTransform Pose;
		if (!Editor.Pose(Tail, Pose) || !ToScreen(Pose.TransformPosition(Editor.World()->ModelBox(Tail).GetCenter()), At)) return false;
		bCtrlHeld = true;
		ClickAt(At);
		Queue([this] { bCtrlHeld = false; });
	}
	else if (W[0] == TEXT("slide")) // TAG, how far from 0 to 1
	{
		const TSharedPtr<SWidget> Target = Find(TEXT("@") + W[1]);
		if (!Target) return false;
		const FGeometry& G = Target->GetTickSpaceGeometry();
		const FVector2D Size(G.GetLocalSize());
		DragPath(FVector2D(G.LocalToAbsolute(Size / 2)), FVector2D(G.LocalToAbsolute(FVector2D(Size.X * N(2), Size.Y / 2))), EKeys::LeftMouseButton);
	}
	else if (W[0] == TEXT("menu")) // a right click on a model
	{
		FTransform Pose;
		if (!Editor.Pose(Tail, Pose)) return false;
		const FBox Box = Editor.World()->ModelBox(Tail);
		if (!ToScreen(Box.IsValid ? Pose.TransformPosition(Box.GetCenter()) : Pose.GetLocation(), At)) return false;
		Queue([=, this] { MouseTo(At); });
		Queue([this] { Button(EKeys::RightMouseButton, true); });
		Queue([this] { Button(EKeys::RightMouseButton, false); });
		Queue([] {});
	}
	else if (W[0] == TEXT("ground"))
	{
		if (!ToScreen(Ground(1), At)) return false;
		ClickAt(At);
	}
	else if (W[0] == TEXT("drag"))
	{
		using EHandle = FRobosimEditor::EHandle;
		const EHandle Handle = W[1] == TEXT("X") ? EHandle::X : W[1] == TEXT("Y") ? EHandle::Y : W[1] == TEXT("Z") ? EHandle::Z : EHandle::Ground;
		const TArray<FVector> Points = Editor.HandleLine(Handle);
		if (Points.IsEmpty()) return false;
		const FVector Grip = Points.Num() == 2 ? FMath::Lerp(Points[0], Points[1], 0.8) : Points.Num() == 5 ? (Points[0] + Points[2]) / 2 : Points[5];
		if (!ToScreen(Grip, At)) return false;
		DragPath(At, At + FVector2D(N(2), N(3)), EKeys::LeftMouseButton);
	}
	else if (W[0] == TEXT("drop"))
	{
		const TSharedPtr<SWidget> Item = Find(W[1]);
		if (!Item || !ToScreen(Ground(2), At)) return false;
		const FGeometry& G = Item->GetTickSpaceGeometry();
		DragPath(FVector2D(G.LocalToAbsolute(FVector2D(G.GetLocalSize()) / 2)), At, EKeys::LeftMouseButton);
	}
	else if (W[0] == TEXT("rightdrag"))
	{
		const FGeometry& G = Editor.Widget->GetTickSpaceGeometry();
		At = FVector2D(G.LocalToAbsolute(FVector2D(G.GetLocalSize()) / 2));
		DragPath(At, At + FVector2D(N(1), N(2)), EKeys::RightMouseButton);
	}
	else if (W[0] == TEXT("wheel"))
	{
		const FGeometry& G = Editor.Widget->GetTickSpaceGeometry();
		MouseTo(FVector2D(G.LocalToAbsolute(FVector2D(G.GetLocalSize()) / 2)));
		Slate.ProcessMouseWheelOrGestureEvent(FPointerEvent(0u, 0u, Mouse, Mouse, Down, EKeys::Invalid, float(N(1)), FModifierKeysState()), nullptr);
	}
	else if (W[0] == TEXT("key"))
	{
		FString Name = Tail;
		const bool bCtrl = Name.RemoveFromStart(TEXT("ctrl+")), bShift = Name.RemoveFromStart(TEXT("shift+"));
		const FModifierKeysState Mods(bShift, false, bCtrl, false, false, false, false, false, false);
		const FKeyEvent Event(FKey(*Name), Mods, 0u, false, 0, 0);
		if (!Event.GetKey().IsValid()) { Fail(TEXT("no key ") + Name); return true; }
		Queue([Event] { FSlateApplication::Get().ProcessKeyDownEvent(Event); });
		Queue([Event] { FSlateApplication::Get().ProcessKeyUpEvent(Event); });
	}
	else if (W[0] == TEXT("hold"))
	{
		const FKeyEvent Event(FKey(*W[1]), FModifierKeysState(), 0u, false, 0, 0);
		if (!Event.GetKey().IsValid()) { Fail(TEXT("no key ") + W[1]); return true; }
		Queue([this, Event, For = N(2)] { FSlateApplication::Get().ProcessKeyDownEvent(Event); Rest = For; });
		Queue([Event] { FSlateApplication::Get().ProcessKeyUpEvent(Event); });
	}
	else if (W[0] == TEXT("pull"))
	{
		FTransform Pose;
		if (!Editor.Pose(W[1], Pose) || !ToScreen(Pose.TransformPosition(Editor.World()->ModelBox(W[1]).GetCenter()), At)) return false;
		const FVector2D To = At + FVector2D(N(2), N(3));
		Queue([=, this] { bShiftHeld = true; MouseTo(At); });
		Queue([this] { Button(EKeys::LeftMouseButton, true); });
		for (int32 I = 1; I <= 40; ++I) Queue([=, this] { MouseTo(FMath::Lerp(At, To, I / 40.0)); });
		Queue([this, For = N(4)] { Rest = For; });
		if (W.IsValidIndex(5)) Queue([Picture = W[5]] { FScreenshotRequest::RequestScreenshot(Picture, true, false); });
		for (int32 I = 0; I < 10; ++I) Queue([] {});
		Queue([this] { Button(EKeys::LeftMouseButton, false); bShiftHeld = false; });
	}
	else if (W[0] == TEXT("point")) // clicks where this place of the world is in the picture
	{
		if (!ToScreen(FVector(N(1) * 100, -N(2) * 100, N(3) * 100), At)) return false;
		ClickAt(At);
	}
	else if (W[0] == TEXT("open")) Editor.Open(Tail);
	else if (W[0] == TEXT("type"))
	{
		// Replaces what the focused field holds.
		const FModifierKeysState Ctrl(false, false, true, false, false, false, false, false, false);
		Queue([Ctrl] { FSlateApplication::Get().ProcessKeyDownEvent(FKeyEvent(EKeys::A, Ctrl, 0u, false, 'A', 'A')); });
		for (const TCHAR C : Tail) Queue([C] { FSlateApplication::Get().ProcessKeyCharEvent(FCharacterEvent(C, FModifierKeysState(), 0, false)); });
	}
	else if (W[0] == TEXT("shot"))
	{
		FScreenshotRequest::RequestScreenshot(Tail, true, false);
		Wait = 1;
	}
	else if (W[0] == TEXT("look"))
	{
		APlayerController* Player = Editor.World()->GetWorld()->GetFirstPlayerController();
		const FVector From(N(1) * 100, -N(2) * 100, N(3) * 100), To(N(4) * 100, -N(5) * 100, N(6) * 100);
		Player->GetPawn()->SetActorLocation(From);
		Player->SetControlRotation((To - From).Rotation());
		Wait = 0.3;
	}
	else if (W[0] == TEXT("expect"))
	{
		if (!Expect(W)) return false;
		++Checks;
	}
	else Fail(TEXT("unknown command ") + W[0]);
	return true;
}

bool FRobosimScript::Expect(const TArray<FString>& W)
{
	const FString What = W.IsValidIndex(1) ? W[1] : FString(), Name = W.IsValidIndex(2) ? W[2] : FString();
	auto N = [&](int32 I) { return W.IsValidIndex(I) ? FCString::Atod(*W[I]) : 0; };
	const ARobosimWorld& World = *Editor.World();
	FTransform At;
	const bool bThere = Editor.Pose(Name, At);
	const rs_pose P = RobosimFrames::Pose(At);
	if (What == TEXT("pose") || What == TEXT("yaw"))
	{
		const double Yaw = FMath::RadiansToDegrees(FMath::Atan2(2 * (P.q[0] * P.q[3] + P.q[1] * P.q[2]), 1 - 2 * (P.q[2] * P.q[2] + P.q[3] * P.q[3])));
		return bThere && (What == TEXT("yaw") ? FMath::Abs(FRotator::NormalizeAxis(Yaw - N(3))) <= N(4)
			: FMath::Abs(P.p[0] - N(3)) <= N(6) && FMath::Abs(P.p[1] - N(4)) <= N(6) && FMath::Abs(P.p[2] - N(5)) <= N(6));
	}
	if (What == TEXT("view")) // topic, text that its message has to contain
	{
		for (const auto& V : Editor.Views().Views())
			if (V->Topic == Name) return V->Kind != RS_VIEW_NOTHING && V->Rate >= N(3) && (!W.IsValidIndex(4) || V->Text.Contains(W[4]));
		return false;
	}
	if (What == TEXT("noview")) return !Editor.Views().IsOpen(Name);
	if (What == TEXT("home")) return Editor.bHome;
	if (What == TEXT("nohome")) return !Editor.bHome;
	if (What == TEXT("world")) return FPaths::GetBaseFilename(Editor.World()->GetWorldFile()) == Name;
	if (What == TEXT("asset")) return Editor.Library().ContainsByPredicate([&](const auto& A) { return A->Name == Name; });
	if (What == TEXT("part") || What == TEXT("nopart")) return (What == TEXT("part")) == Editor.Parts.ContainsByPredicate([&](const auto& P) { return P->Name == Name; }); // of the model whose window is open
	if (What == TEXT("flight")) return Editor.FlightOf(Name) && Editor.FlightOf(Name)->bReady;
	using EDress = ARobosimWorld::EDress;
	if (What == TEXT("through") || What == TEXT("wire") || What == TEXT("solid"))
		return World.DressOf(Name) == (What == TEXT("through") ? EDress::Glass : What == TEXT("wire") ? EDress::Wire : EDress::Solid);
	if (What == TEXT("map") || What == TEXT("nomap")) return Editor.bMap == (What == TEXT("map"));
	if (What == TEXT("higher") || What == TEXT("lower")) // model, metres above z = 0
	{
		FTransform There;
		return Editor.Pose(Name, There) && (What == TEXT("higher")) == (There.GetLocation().Z / 100 > N(3));
	}
	if (What == TEXT("selected")) return Editor.Selected == Name;
	if (What == TEXT("count")) return Editor.Selection().Num() == int32(N(2)); // of the selected models
	if (What == TEXT("size")) // of the box around it: x y z tolerance
	{
		const FVector Size = World.ModelBox(Name).GetSize() / 100;
		return bThere && Size.Equals(FVector(N(3), N(4), N(5)), N(6));
	}
	if (What == TEXT("sun")) // height direction tolerance
	{
		double Height = 0, Direction = 0;
		return Editor.SunAngles(Height, Direction) && FMath::Abs(Height - N(2)) <= N(4) && FMath::Abs(FRotator::NormalizeAxis(Direction - N(3))) <= N(4);
	}
	if (What == TEXT("weather")) // visibility rain clouds wet snow snow_cover, as many as given, each within a tenth
	{
		const rs_weather Is = Editor.GetWeather();
		const double Values[6] = {Is.visibility, Is.rain, Is.clouds, Is.wet, Is.snow, Is.snow_cover};
		for (int32 K = 0; K < FMath::Min(6, W.Num() - 2); ++K)
			if (FMath::Abs(Values[K] - N(2 + K)) > 0.1 * FMath::Max(1.0, N(2 + K))) return false;
		return true;
	}
	if (What == TEXT("told")) // what, key=value that rs_tell answers
	{
		FString Answer;
		TArray<FString> Told;
		World.Tell(TCHAR_TO_UTF8(*Name), FString(), Answer);
		Answer.ParseIntoArrayWS(Told);
		return W.IsValidIndex(3) && Told.Contains(W[3]);
	}
	if (What == TEXT("answer")) // what, one word that is told, text that has to be in the answer
	{
		FString Answer;
		World.Tell(TCHAR_TO_UTF8(*Name), W.IsValidIndex(3) ? W[3] : FString(), Answer);
		return W.IsValidIndex(4) && Answer.Contains(W[4]);
	}
	if (What == TEXT("lens") || What == TEXT("fault")) // MODEL/SENSOR, key=value
	{
		FString Answer;
		TArray<FString> Told;
		World.Tell(What == TEXT("lens") ? "camera" : "sensor", (What == TEXT("lens") ? TEXT("camera=") : TEXT("sensor=")) + Name, Answer);
		Answer.ParseIntoArrayWS(Told);
		return W.IsValidIndex(3) && Told.Contains(W[3]);
	}
	if (What == TEXT("battery")) // model, charge within 0.02
	{
		FString Answer, Charge;
		World.Tell("battery", TEXT("model=") + Name, Answer);
		return Answer.Split(TEXT("charge="), nullptr, &Charge) && FMath::Abs(FCString::Atod(*Charge) - N(3)) < 0.02;
	}
	if (What == TEXT("air")) // height, degrees there, tolerance
	{
		return FMath::Abs(World.AirAt(FVector(0, 0, N(2) * 100)).temperature - N(3)) <= N(4);
	}
	if (What == TEXT("wind")) // speed direction turbulence gust, as many as given, each within a tenth, and the name of the recording
	{
		const rs_wind Is = Editor.GetWind();
		const double Values[4] = {Is.speed, Is.direction, Is.turbulence, Is.gust};
		for (int32 K = 0; K < FMath::Min(4, W.Num() - 2); ++K)
			if (FMath::Abs(Values[K] - N(2 + K)) > 0.1 * FMath::Max(1.0, N(2 + K))) return false;
		return W.Num() <= 6 || W[6].Equals(UTF8_TO_TCHAR(Is.record));
	}
	if (What == TEXT("joint")) // of the selected model
	{
		for (const rs_joint& J : Editor.Hands.Joints())
			if (Name == UTF8_TO_TCHAR(J.name)) return FMath::Abs(J.position - N(3)) <= N(4);
		return false;
	}
	if (What == TEXT("setting")) // group|name (_ for blanks), value
	{
		for (const auto& S : Editor.Settings)
			if ((S->Group + TEXT("|") + S->Name).Replace(TEXT(" "), TEXT("_")) == Name && W.IsValidIndex(3)) return S->New == W[3];
		return false;
	}
	if (What == TEXT("mass")) // of a link, while the frames are shown
	{
		for (const rs_frame& F : Editor.Insight.Frames())
			if (F.kind == RS_FRAME_MASS && Name == UTF8_TO_TCHAR(F.name)) return FMath::Abs(F.mass - N(3)) < 1e-6;
		return false;
	}
	if (What == TEXT("rate")) // topic, from, to
	{
		for (const auto& V : Editor.Views().Views())
			if (V->Topic == Name) return V->Rate >= N(3) && V->Rate <= N(4);
		return false;
	}
	if (What == TEXT("route")) // model, a part of what rs_tell says about its way
	{
		FString Answer;
		return World.Tell("route", TEXT("model=") + Name, Answer) && Answer.Contains(W[3]);
	}
	if (What == TEXT("sight")) // topic, the way that its camera looks as it is drawn, degrees from left to right
	{
		for (const auto& V : Editor.Views().Views())
			if (const TArray<FVector> S = Editor.Sight(*V); V->Topic == Name && S.Num() == 5)
			{
				const FVector Way = ((S[1] + S[2] + S[3] + S[4]) / 4 - S[0]).GetSafeNormal();
				const double Half = FMath::RadiansToDegrees(FMath::Acos(FVector::DotProduct(((S[2] + S[3]) / 2 - S[0]).GetSafeNormal(), Way)));
				return FVector::Dist(Way, FVector(N(3), -N(4), N(5))) < 0.02 && FMath::Abs(2 * Half - N(6)) < 0.5;
			}
		return false;
	}
	if (What == TEXT("follows")) return Editor.Followed == Name;
	if (What == TEXT("pace")) return Editor.Pace == N(2);
	if (What == TEXT("measured")) // metres, tolerance
		return Editor.Measured.Num() == 2 && FMath::Abs(FVector::Dist(Editor.Measured[0], Editor.Measured[1]) / 100 - N(2)) <= N(3);
	if (What == TEXT("eye")) // x y z of the camera, tolerance
		return FVector::Dist(World.GetWorld()->GetFirstPlayerController()->GetPawn()->GetActorLocation(), FVector(N(2) * 100, -N(3) * 100, N(4) * 100)) <= N(5) * 100;
	if (What == TEXT("pictures")) // so many are in the folder of the kept ones
	{
		TArray<FString> Files;
		IFileManager::Get().FindFiles(Files, *(FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_PICTURES")) / TEXT("*.png")), true, false);
		return Files.Num() == int32(N(2));
	}
	if (What == TEXT("contacts")) return World.GetRunner() && Editor.Insight.Contacts().Num() >= int32(N(2)) && Editor.Insight.Contacts().Num() <= int32(N(3));
	if (What == TEXT("collected")) return Editor.Collected() >= int32(N(2)) && Editor.Collected() <= int32(N(3));
	if (What == TEXT("frames")) return Editor.Insight.Frames().Num() == int32(N(2));
	if (What == TEXT("curve")) // topic, number, at least so many samples
	{
		for (const auto& V : Editor.Views().Views())
			for (const auto& C : V->Curves)
				if (V->Topic == Name && W.IsValidIndex(4) && C.Name == W[3]) return C.Samples.Num() >= int32(N(4));
		return false;
	}
	if (What == TEXT("particles")) return World.NumParticles() >= int32(N(2)) && World.NumParticles() <= int32(N(3));
	if (What == TEXT("markers")) return World.NumMarkers() == int32(N(2));
	if (What == TEXT("model")) return bThere;
	if (What == TEXT("gone")) return !World.ModelNames().Contains(Name);
	if (What == TEXT("paused")) return World.IsPaused();
	if (What == TEXT("running")) return !World.IsPaused();
	if (What == TEXT("file")) return FPaths::FileExists(Name);
	if (What == TEXT("world")) return FPaths::GetBaseFilename(World.GetWorldFile()) == Name;
	return false;
}
