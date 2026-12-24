#include "RobosimEditor.h"

#include "Engine/GameViewportClient.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "RobosimEditorUi.h"
#include "RobosimScript.h"
#include "SceneView.h"

namespace
{
	TArray<FString> ResourceFolders()
	{
		TArray<FString> Folders;
		FPlatformMisc::GetEnvironmentVariable(TEXT("GZ_SIM_RESOURCE_PATH")).ParseIntoArray(Folders, TEXT(":"));
		return Folders;
	}

	FString UserWorlds() { return FPlatformMisc::GetEnvironmentVariable(TEXT("HOME")) / TEXT("robosim/worlds"); }

	// Stands on the point where it is put.
	FString Shape(const TCHAR* Name, const TCHAR* Geometry, double Height, double Inertia)
	{
		return FString::Printf(TEXT("<sdf version='1.9'><model name='%s'><link name='link'><pose>0 0 %g 0 0 0</pose>"
			"<inertial><mass>1</mass><inertia><ixx>%g</ixx><iyy>%g</iyy><izz>%g</izz></inertia></inertial>"
			"<collision name='collision'><geometry>%s</geometry></collision>"
			"<visual name='visual'><geometry>%s</geometry><material><diffuse>0.75 0.75 0.75 1</diffuse></material></visual>"
			"</link></model></sdf>"), Name, Height / 2, Inertia, Inertia, Inertia, Geometry, Geometry);
	}

	FString NameOf(const FRobosimApi& Api, rs_world* W, rs_id Id)
	{
		TArray<rs_entity> All;
		All.SetNumZeroed(Api.rs_entities(W, nullptr, 0));
		Api.rs_entities(W, All.GetData(), All.Num());
		for (const rs_entity& E : All)
			if (E.id == Id) return UTF8_TO_TCHAR(E.name);
		return FString();
	}

	rs_id IdOf(const FRobosimApi& Api, rs_world* W, const FString& Name)
	{
		TArray<rs_entity> All;
		All.SetNumZeroed(Api.rs_entities(W, nullptr, 0));
		Api.rs_entities(W, All.GetData(), All.Num());
		for (const rs_entity& E : All)
			if (E.kind == RS_MODEL && E.parent == 0 && Name == UTF8_TO_TCHAR(E.name)) return E.id;
		return 0;
	}

	FString Text(const char* Error) { return UTF8_TO_TCHAR(Error); }
}

TSharedPtr<FRobosimEditor> FRobosimEditor::Create(ARobosimWorld& Robots)
{
	UGameViewportClient* Viewport = Robots.GetWorld()->GetGameViewport();
	APlayerController* Player = Robots.GetWorld()->GetFirstPlayerController();
	if (!Viewport || !Player) return nullptr;
	TSharedPtr<FRobosimEditor> Editor = MakeShared<FRobosimEditor>();
	Editor->Robots = &Robots;
	Editor->FindAssets();
	Editor->Topics = MakeUnique<FRobosimViews>(Robots);
	Editor->Widget = SNew(SRobosimEditor, Editor.ToSharedRef());
	Viewport->AddViewportWidgetContent(Editor->Widget.ToSharedRef(), 10);
	Player->SetShowMouseCursor(true);
	FInputModeUIOnly Input;
	Input.SetWidgetToFocus(Editor->Widget);
	Player->SetInputMode(Input);
	FString File;
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimScript="), File))
		Editor->Script = MakeUnique<FRobosimScript>(*Editor, File);
	return Editor;
}

FRobosimEditor::~FRobosimEditor() = default;

void FRobosimEditor::FindAssets()
{
	auto Basic = [this](const TCHAR* Name, const FString& Source) { Assets.Add(MakeShared<FAsset>(FAsset{Name, TEXT("Shapes"), Source})); };
	Basic(TEXT("Box"), Shape(TEXT("box"), TEXT("<box><size>1 1 1</size></box>"), 1, 0.1667));
	Basic(TEXT("Sphere"), Shape(TEXT("sphere"), TEXT("<sphere><radius>0.5</radius></sphere>"), 1, 0.1));
	Basic(TEXT("Cylinder"), Shape(TEXT("cylinder"), TEXT("<cylinder><radius>0.5</radius><length>1</length></cylinder>"), 1, 0.1458));
	TSet<FString> Seen;
	for (const FString& Folder : ResourceFolders())
	{
		TArray<FString> Names;
		IFileManager::Get().FindFiles(Names, *(Folder / TEXT("*")), false, true);
		Names.Sort();
		for (const FString& Name : Names)
		{
			// The first folder on the path wins, as it does in Gazebo.
			if (!FPaths::FileExists(Folder / Name / TEXT("model.config")) || Seen.Contains(Name)) continue;
			Seen.Add(Name);
			const bool bOwn = Folder.EndsWith(TEXT("assets/models"));
			Assets.Add(MakeShared<FAsset>(FAsset{Name, bOwn ? TEXT("Scenery") : TEXT("Robots and parts"), TEXT("model://") + Name}));
		}
	}
}

TArray<FString> FRobosimEditor::Worlds() const
{
	TArray<FString> Folders = {UserWorlds(), FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("../worlds"))}, Found;
	Folders.Append(ResourceFolders());
	for (const FString& Folder : Folders)
	{
		TArray<FString> Files;
		IFileManager::Get().FindFiles(Files, *(Folder / TEXT("*.sdf")), true, false);
		Files.Sort();
		for (const FString& File : Files)
		{
			FString Content;
			if (FFileHelper::LoadFileToString(Content, *(Folder / File)) && Content.Contains(TEXT("<world"))) Found.AddUnique(Folder / File);
		}
	}
	return Found;
}

bool FRobosimEditor::Pose(const FString& Name, FTransform& Out) const
{
	return !Name.IsEmpty() && Robots.IsValid() && Robots->FindModel(Name, Out);
}

void FRobosimEditor::Say(const FString& What, bool bIsError)
{
	Message = What;
	bError = bIsError;
	MessageUntil = FPlatformTime::Seconds() + (bIsError ? 10 : 5);
	UE_LOG(LogRobosim, Display, TEXT("Editor: %s"), *What);
}

// Edits

void FRobosimEditor::Edit(ARobosimWorld::FEdit What, TFunction<void()> Then)
{
	if (!Robots.IsValid()) return;
	Robots->Do(MoveTemp(What), [Weak = AsWeak(), Then = MoveTemp(Then)](const FString& Error)
	{
		const TSharedPtr<FRobosimEditor> Self = Weak.Pin();
		if (!Self) return;
		if (!Error.IsEmpty()) Self->Say(Error, true);
		else if (Then) Then();
	});
}

void FRobosimEditor::Did(const FString& Label, TFunction<void()> UndoIt, TFunction<void()> RedoIt)
{
	Done.Add({Label, MoveTemp(UndoIt), MoveTemp(RedoIt), ++LastId});
	Undone.Reset();
	Say(Label);
}

void FRobosimEditor::Undo()
{
	if (Done.IsEmpty() || Grabbed != EHandle::None) return;
	FChange Last = Done.Pop();
	Last.Undo();
	Say(TEXT("Undone: ") + Last.Label);
	Undone.Add(MoveTemp(Last));
}

void FRobosimEditor::Redo()
{
	if (Undone.IsEmpty() || Grabbed != EHandle::None) return;
	FChange Next = Undone.Pop();
	Next.Redo();
	Say(TEXT("Redone: ") + Next.Label);
	Done.Add(MoveTemp(Next));
}

void FRobosimEditor::Spawn(const FString& Source, const FString& Name, const FTransform& At, TFunction<void(const FString&)> Then)
{
	TSharedRef<FString, ESPMode::ThreadSafe> Given = MakeShared<FString, ESPMode::ThreadSafe>();
	Edit([=, Pose = RobosimFrames::Pose(At)](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const rs_id Id = Api.rs_spawn(W, TCHAR_TO_UTF8(*Source), Name.IsEmpty() ? nullptr : TCHAR_TO_UTF8(*Name), &Pose, Error, sizeof Error);
		if (Id) *Given = NameOf(Api, W, Id);
		return Id ? FString() : Text(Error);
	}, [this, Given, Then = MoveTemp(Then)]
	{
		Selected = *Given;
		if (Then) Then(*Given);
	});
}

void FRobosimEditor::RemoveModel(const FString& Name)
{
	Edit([Name](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		return Api.rs_remove(W, IdOf(Api, W, Name), Error, sizeof Error) ? Text(Error) : FString();
	});
}

void FRobosimEditor::SetPose(const FString& Name, const FTransform& To)
{
	Edit([Name, Pose = RobosimFrames::Pose(To)](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		return Api.rs_set_pose(W, IdOf(Api, W, Name), &Pose, Error, sizeof Error) ? Text(Error) : FString();
	});
}

void FRobosimEditor::Add(const FAsset& Asset, const FVector& Point)
{
	const FTransform At(FQuat::Identity, Point);
	Spawn(Asset.Source, FString(), At, [this, Source = Asset.Source, At](const FString& Name)
	{
		Did(TEXT("Added ") + Name, [this, Name] { RemoveModel(Name); }, [this, Source, Name, At] { Spawn(Source, Name, At); });
	});
}

void FRobosimEditor::AddInView(const FAsset& Asset)
{
	FVector Point;
	if (PointUnder(FVector2D(0.5, 0.6), Point)) Add(Asset, Point);
}

void FRobosimEditor::Remove()
{
	FTransform At;
	if (!Pose(Selected, At) || Grabbed != EHandle::None) return;
	const FString Name = Selected;
	TSharedRef<FString, ESPMode::ThreadSafe> Source = MakeShared<FString, ESPMode::ThreadSafe>();
	Edit([Name, Source](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const rs_id Id = IdOf(Api, W, Name);
		// Without its text it could not come back, so it is taken first.
		TArray<char> Buffer;
		Buffer.SetNumZeroed(Api.rs_model_sdf(W, Id, nullptr, 0, Error, sizeof Error) + 1);
		if (Buffer.Num() < 2 || !Api.rs_model_sdf(W, Id, Buffer.GetData(), Buffer.Num(), Error, sizeof Error)) return Text(Error);
		*Source = UTF8_TO_TCHAR(Buffer.GetData());
		return Api.rs_remove(W, Id, Error, sizeof Error) ? Text(Error) : FString();
	}, [this, Name, Source, At]
	{
		if (Selected == Name) Selected.Empty();
		Did(TEXT("Removed ") + Name, [this, Name, Source, At] { Spawn(*Source, Name, At); }, [this, Name] { RemoveModel(Name); });
	});
}

void FRobosimEditor::Duplicate()
{
	FTransform At;
	if (!Pose(Selected, At)) return;
	const FBox Box = Robots->ModelBox(Selected);
	At.AddToTranslation(FVector(Box.IsValid ? FMath::Clamp(Box.GetSize().GetMax() + 20.0, 50.0, 1500.0) : 100.0, 0, 0));
	TSharedRef<FString, ESPMode::ThreadSafe> Source = MakeShared<FString, ESPMode::ThreadSafe>();
	Edit([Name = Selected, Source](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const rs_id Id = IdOf(Api, W, Name);
		TArray<char> Buffer;
		Buffer.SetNumZeroed(Api.rs_model_sdf(W, Id, nullptr, 0, Error, sizeof Error) + 1);
		if (Buffer.Num() < 2 || !Api.rs_model_sdf(W, Id, Buffer.GetData(), Buffer.Num(), Error, sizeof Error)) return Text(Error);
		*Source = UTF8_TO_TCHAR(Buffer.GetData());
		return FString();
	}, [this, Source, At]
	{
		Spawn(*Source, FString(), At, [this, Source, At](const FString& Name)
		{
			Did(TEXT("Copied to ") + Name, [this, Name] { RemoveModel(Name); }, [this, Source, Name, At] { Spawn(*Source, Name, At); });
		});
	});
}

void FRobosimEditor::MoveTo(const FTransform& To)
{
	FTransform From;
	if (!Pose(Selected, From)) return;
	SetPose(Selected, To);
	Did(TEXT("Moved ") + Selected, [this, Name = Selected, From] { SetPose(Name, From); }, [this, Name = Selected, To] { SetPose(Name, To); });
}

void FRobosimEditor::TogglePause()
{
	if (Grabbed != EHandle::None || !Robots.IsValid()) return;
	const bool bPause = !Robots->IsPaused();
	Edit([bPause](const FRobosimApi& Api, rs_world* W) { Api.rs_set_paused(W, bPause); return FString(); });
	Say(bPause ? TEXT("Paused") : TEXT("Running"));
}

void FRobosimEditor::StepOnce()
{
	if (!Robots.IsValid() || !Robots->IsPaused()) return;
	Edit([](const FRobosimApi& Api, rs_world* W)
	{
		Api.rs_set_paused(W, 0);
		const int Failed = Api.rs_step(W, 1);
		Api.rs_set_paused(W, 1);
		return Failed ? FString(TEXT("The step failed")) : FString();
	});
}

FString FRobosimEditor::SavePath() const
{
	if (!SavedPath.IsEmpty()) return SavedPath;
	// Worlds that came with the program or with PX4 are not written over by habit.
	return UserWorlds() / FPaths::GetBaseFilename(Robots.IsValid() ? Robots->GetWorldFile() : TEXT("world")) + TEXT(".sdf");
}

void FRobosimEditor::Save(const FString& Path)
{
	IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path), true);
	Edit([Path](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		return Api.rs_save(W, TCHAR_TO_UTF8(*Path), Error, sizeof Error) ? Text(Error) : FString();
	}, [this, Path, AtState = State()]
	{
		SavedPath = Path;
		SavedState = AtState;
		Dialog = EDialog::None;
		Say(TEXT("Saved ") + Path);
	});
}

void FRobosimEditor::SaveOrAsk()
{
	if (SavedPath.IsEmpty()) Dialog = EDialog::Save;
	else Save(SavedPath);
}

void FRobosimEditor::Open(const FString& Path)
{
	FString Content;
	const bool bRecording = FPaths::FileExists(Path / TEXT("state.tlog"));
	if (!bRecording && (!FFileHelper::LoadFileToString(Content, *Path) || !Content.Contains(TEXT("<world"))))
	{
		Say(TEXT("There is no world in ") + Path, true);
		return;
	}
	Done.Reset();
	Undone.Reset();
	SavedState = 0;
	Selected.Empty();
	Grabbed = EHandle::None;
	bPoseUnderWay = bPoseWaiting = bResume = false;
	SavedPath = FPaths::IsUnderDirectory(Path, UserWorlds()) ? Path : FString();
	Dialog = EDialog::None;
	Topics->CloseAll();
	Robots->OpenWorld(Path);
	Say(TEXT("Opened ") + Path);
}

void FRobosimEditor::ToggleView(const FString& Topic)
{
	const FString Error = Topics->Toggle(Topic);
	if (!Error.IsEmpty()) Say(Error, true);
}

bool FRobosimEditor::Key(const FKey& K, bool bCtrl, bool bShift)
{
	if (bCtrl)
	{
		if (K == EKeys::Z) bShift ? Redo() : Undo();
		else if (K == EKeys::Y) Redo();
		else if (K == EKeys::D) Duplicate();
		else if (K == EKeys::S) SaveOrAsk();
		else if (K == EKeys::O) Dialog = EDialog::Open;
		else return false;
		return true;
	}
	if (K == EKeys::W) Mode = EMode::Move;
	else if (K == EKeys::E) Mode = EMode::Turn;
	else if (K == EKeys::F) Focus();
	else if (K == EKeys::T) bTopics = !bTopics;
	else if (K == EKeys::Delete) Remove();
	else if (K == EKeys::SpaceBar) TogglePause();
	else if (K == EKeys::Escape) Dialog != EDialog::None ? void(Dialog = EDialog::None) : Selected.Empty();
	else return false;
	return true;
}

// The picture

void FRobosimEditor::Tick(float DeltaSeconds)
{
	if (!Robots.IsValid()) return;
	const APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	const ULocalPlayer* Local = Player ? Player->GetLocalPlayer() : nullptr;
	FSceneViewProjectionData View;
	if (Local && Local->ViewportClient && Local->GetProjectionData(Local->ViewportClient->Viewport, View))
	{
		ViewProjection = View.ComputeViewProjectionMatrix();
		Inverse = ViewProjection.InverseFast();
		Eye = View.ViewOrigin;
	}
	Topics->Tick(bTopics);
	FTransform At;
	if (!Selected.IsEmpty() && !Pose(Selected, At)) Selected.Empty();
	if (FPlatformTime::Seconds() > MessageUntil) Message.Empty();
	if (bLooking && Player && Player->GetPawn())
	{
		FVector Go = FVector::ZeroVector;
		const FRotationMatrix Axes(Player->GetControlRotation());
		auto Push = [&](const FKey& K, const FVector& Way) { if (Held.Contains(K)) Go += Way; };
		Push(EKeys::W, Axes.GetUnitAxis(EAxis::X)), Push(EKeys::S, -Axes.GetUnitAxis(EAxis::X));
		Push(EKeys::D, Axes.GetUnitAxis(EAxis::Y)), Push(EKeys::A, -Axes.GetUnitAxis(EAxis::Y));
		Push(EKeys::E, FVector::UpVector), Push(EKeys::Q, FVector::DownVector);
		const bool bFast = Held.Contains(EKeys::LeftShift);
		Player->GetPawn()->AddActorWorldOffset(Go.GetSafeNormal() * Speed * (bFast ? 4 : 1) * DeltaSeconds);
	}
	if (Script) Script->Tick(DeltaSeconds);
}

bool FRobosimEditor::Project(const FVector& Point, FVector2D& Out) const
{
	const FVector4 P = ViewProjection.TransformFVector4(FVector4(Point, 1));
	if (P.W < 1) return false; // behind the camera
	Out = FVector2D(0.5 + 0.5 * P.X / P.W, 0.5 - 0.5 * P.Y / P.W);
	return true;
}

void FRobosimEditor::Ray(const FVector2D& At, FVector& Origin, FVector& Direction) const
{
	const FVector4 P = Inverse.TransformFVector4(FVector4(2 * At.X - 1, 1 - 2 * At.Y, 0.5, 1));
	Origin = Eye;
	Direction = (FVector(P) / P.W - Eye).GetSafeNormal();
}

bool FRobosimEditor::PointUnder(const FVector2D& At, FVector& Out) const
{
	FVector Origin, Direction;
	Ray(At, Origin, Direction);
	ARobosimWorld::FHit Hit;
	if (Robots.IsValid() && Robots->Raycast(Origin, Direction, Hit) && FVector::Dist(Origin, Hit.Point) < 20000)
		Out = Hit.Point;
	else
		Out = Origin + Direction * 1000; // into the sky, or a world without ground
	return true;
}

FVector FRobosimEditor::Axis(EHandle Handle)
{
	// The axes of SDF: y points the other way in Unreal.
	return Handle == EHandle::X ? FVector(1, 0, 0) : Handle == EHandle::Y ? FVector(0, -1, 0) : FVector(0, 0, 1);
}

double FRobosimEditor::HandleSize() const
{
	FTransform At;
	return Pose(Selected, At) ? FMath::Max(FVector::Dist(Eye, At.GetLocation()) * 0.13, 5.0) : 0;
}

TArray<FVector> FRobosimEditor::HandleLine(EHandle Handle) const
{
	FTransform At;
	if (!Pose(Selected, At) || Handle == EHandle::None) return {};
	const FVector C = At.GetLocation(), A = Axis(Handle);
	const double Size = HandleSize();
	if (Mode == EMode::Move)
	{
		if (Handle != EHandle::Ground) return {C, C + A * Size};
		const FVector X = Axis(EHandle::X) * Size * 0.32, Y = Axis(EHandle::Y) * Size * 0.32;
		return {C + X * 0.35 + Y * 0.35, C + X + Y * 0.35, C + X + Y, C + X * 0.35 + Y, C + X * 0.35 + Y * 0.35};
	}
	if (Handle == EHandle::Ground) return {};
	FVector U, V;
	A.FindBestAxisVectors(U, V);
	TArray<FVector> Ring;
	for (int32 I = 0; I <= 64; ++I)
	{
		const double T = I * UE_DOUBLE_TWO_PI / 64;
		Ring.Add(C + (U * FMath::Cos(T) + V * FMath::Sin(T)) * Size * 0.85);
	}
	return Ring;
}

FRobosimEditor::EHandle FRobosimEditor::HandleAt(const FVector2D& At, const FVector2D& Size) const
{
	EHandle Best = EHandle::None;
	double Nearest = 10; // pixels
	for (const EHandle Handle : {EHandle::Ground, EHandle::X, EHandle::Y, EHandle::Z})
	{
		const TArray<FVector> Line = HandleLine(Handle);
		FVector2D Last, Next, Middle(0, 0);
		int32 Seen = 0;
		for (int32 I = 0; I < Line.Num(); ++I)
		{
			if (!Project(Line[I], Next)) { Seen = 0; continue; }
			Next *= Size;
			Middle += Next / Line.Num();
			// The first fifth of an arrow is shared by all three.
			if (Seen++ && Mode == EMode::Move && Handle != EHandle::Ground) Last = FMath::Lerp(Last, Next, 0.2);
			if (Seen > 1)
			{
				const double Distance = FVector2D::Distance(FMath::ClosestPointOnSegment2D(At * Size, Last, Next), At * Size);
				if (Distance < Nearest) Nearest = Distance, Best = Handle;
			}
			Last = Next;
		}
		if (Handle == EHandle::Ground && Seen == 5 && FVector2D::Distance(Middle, At * Size) < 10) return Handle;
	}
	return Best;
}

bool FRobosimEditor::OnHandle(const FVector2D& At, FVector& Out) const
{
	FVector Origin, Direction;
	Ray(At, Origin, Direction);
	const FVector C = Before.GetLocation(), A = Axis(Grabbed);
	if (Mode == EMode::Move && Grabbed != EHandle::Ground)
	{
		// The point of the axis that is nearest to the ray.
		const FVector W = C - Origin;
		const double B = A | Direction, Det = 1 - B * B;
		if (Det < 1e-4) return false; // looking along the axis
		Out = C + A * ((B * (Direction | W) - (A | W)) / Det);
		return FVector::Dist(C, Out) < 1e6;
	}
	const double Slope = Direction | A;
	if (FMath::Abs(Slope) < 0.02) return false;
	const double T = ((C - Origin) | A) / Slope;
	Out = Origin + Direction * T;
	return T > 0 && T < 1e6;
}

void FRobosimEditor::Moved(const FVector2D& At, const FVector2D& Size, bool bSnap)
{
	if (Grabbed == EHandle::None)
	{
		Hover = HandleAt(At, Size);
		return;
	}
	FVector Point;
	if (!OnHandle(At, Point)) return;
	Now = Before;
	if (Mode == EMode::Move)
	{
		FVector Way = Point - GrabPoint;
		if (bSnap) Way = Way.GridSnap(25);
		Now.AddToTranslation(Way);
	}
	else
	{
		const FVector C = Before.GetLocation(), A = Axis(Grabbed), From = GrabPoint - C, To = Point - C;
		double Angle = FMath::Atan2((From ^ To) | A, From | To);
		if (bSnap) Angle = FMath::GridSnap(Angle, UE_DOUBLE_PI / 12);
		Now.SetRotation(FQuat(A, Angle) * Before.GetRotation());
	}
	// One request at a time, always with the newest pose.
	if (bPoseUnderWay)
	{
		bPoseWaiting = true;
		return;
	}
	bPoseUnderWay = true;
	bPoseWaiting = false;
	Robots->Do([Name = Selected, Pose = RobosimFrames::Pose(Now)](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		return Api.rs_set_pose(W, IdOf(Api, W, Name), &Pose, Error, sizeof Error) ? Text(Error) : FString();
	}, [Weak = AsWeak(), At, Size, bSnap](const FString& Error)
	{
		const TSharedPtr<FRobosimEditor> Self = Weak.Pin();
		if (!Self) return;
		Self->bPoseUnderWay = false;
		if (!Error.IsEmpty()) Self->Say(Error, true);
		else if (Self->bPoseWaiting && Self->Grabbed != EHandle::None) Self->SetPose(Self->Selected, Self->Now);
		Self->bPoseWaiting = false;
	});
}

bool FRobosimEditor::Pressed(const FVector2D& At, const FVector2D& Size)
{
	Grabbed = HandleAt(At, Size);
	if (Grabbed != EHandle::None && Pose(Selected, Before) && OnHandle(At, GrabPoint))
	{
		Now = Before;
		// Time stands still in the hand; otherwise the physics would pull as well.
		bResume = !Robots->IsPaused();
		if (bResume) Edit([](const FRobosimApi& Api, rs_world* W) { Api.rs_set_paused(W, 1); return FString(); });
		return true;
	}
	Grabbed = EHandle::None;
	FVector Origin, Direction;
	Ray(At, Origin, Direction);
	ARobosimWorld::FHit Hit;
	Selected = Robots->Raycast(Origin, Direction, Hit) && !Hit.bGround ? Hit.Model : FString();
	return false;
}

void FRobosimEditor::Released()
{
	if (Grabbed == EHandle::None) return;
	Grabbed = EHandle::None;
	if (!Now.Equals(Before, 1e-3))
	{
		SetPose(Selected, Now);
		Did((Mode == EMode::Move ? TEXT("Moved ") : TEXT("Turned ")) + Selected,
			[this, Name = Selected, To = Before] { SetPose(Name, To); }, [this, Name = Selected, To = Now] { SetPose(Name, To); });
	}
	if (bResume) Edit([](const FRobosimApi& Api, rs_world* W) { Api.rs_set_paused(W, 0); return FString(); });
	bResume = false;
}

// The camera

void FRobosimEditor::Look(const FVector2D& Pixels)
{
	APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	FRotator Way = Player->GetControlRotation();
	Way.Yaw += Pixels.X * 0.15;
	Way.Pitch = FMath::Clamp(FRotator::NormalizeAxis(Way.Pitch) - Pixels.Y * 0.15, -89.0, 89.0);
	Player->SetControlRotation(Way);
}

void FRobosimEditor::Pan(const FVector2D& Pixels)
{
	APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	const FRotationMatrix Axes(Player->GetControlRotation());
	FTransform At;
	const double Scale = (Pose(Selected, At) ? FVector::Dist(Eye, At.GetLocation()) : 1000) * 0.0011;
	Player->GetPawn()->AddActorWorldOffset((Axes.GetUnitAxis(EAxis::Z) * Pixels.Y - Axes.GetUnitAxis(EAxis::Y) * Pixels.X) * Scale);
}

void FRobosimEditor::Dolly(double Steps)
{
	if (bLooking)
	{
		Speed = FMath::Clamp(Speed * FMath::Pow(1.25, Steps), 20.0, 20000.0);
		Say(FString::Printf(TEXT("Camera speed %.1f m/s"), Speed / 100));
		return;
	}
	APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	FTransform At;
	const double Reach = Pose(Selected, At) ? FMath::Clamp(FVector::Dist(Eye, At.GetLocation()) * 0.15, 5.0, 1000.0) : 150;
	Player->GetPawn()->AddActorWorldOffset(Player->GetControlRotation().Vector() * Reach * Steps);
}

void FRobosimEditor::Focus()
{
	FTransform At;
	if (!Pose(Selected, At)) return;
	const FBox Box = Robots->ModelBox(Selected);
	const FVector Middle = Box.IsValid ? At.TransformPosition(Box.GetCenter()) : At.GetLocation();
	const double Radius = Box.IsValid ? FMath::Max(Box.GetExtent().Size(), 20.0) : 100;
	APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	FRotator Way = Player->GetControlRotation();
	Way.Pitch = FMath::Clamp(FRotator::NormalizeAxis(Way.Pitch), -60.0, -15.0); // from above, never through the ground
	Player->SetControlRotation(Way);
	Player->GetPawn()->SetActorLocation(Middle - Way.Vector() * Radius * 4);
}
