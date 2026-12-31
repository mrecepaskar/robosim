#include "RobosimEditor.h"

#include "HAL/PlatformApplicationMisc.h"
#include "TimerManager.h"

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
#include "RobosimRemote.h"
#include "RobosimScript.h"
#include "RobosimStyle.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "SceneView.h"

using RobosimUi::ResourceFolders;
using RobosimUi::ParseWords;

namespace
{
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
	Editor->Launcher = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_HOME"));
	if (!Editor->Launcher.IsEmpty()) Editor->Launcher /= TEXT("robosim");
	if (!FPaths::FileExists(Editor->Launcher)) Editor->Launcher.Reset();
	Editor->bHome = FParse::Param(FCommandLine::Get(), TEXT("RobosimHome"));
	FString Given;
	Editor->bLookAtWorld = !FParse::Value(FCommandLine::Get(), TEXT("RobosimCamera="), Given, false) && !FParse::Value(FCommandLine::Get(), TEXT("RobosimFollow="), Given);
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
	if (FParse::Value(FCommandLine::Get(), TEXT("RobosimRemote="), File))
		Editor->Remote = MakeUnique<FRobosimRemote>(*Editor, File);
	return Editor;
}


void FRobosimEditor::FindAssets()
{
	auto Basic = [this](const TCHAR* Name, const FString& Source) { Assets.Add(MakeShared<FAsset>(FAsset{Name, TEXT("Shapes"), Source, Name})); };
	Basic(TEXT("Box"), Shape(TEXT("box"), TEXT("<box><size>1 1 1</size></box>"), 1, 0.1667));
	Basic(TEXT("Sphere"), Shape(TEXT("sphere"), TEXT("<sphere><radius>0.5</radius></sphere>"), 1, 0.1));
	auto Light = [this](const TCHAR* Name, const TCHAR* Source) { Assets.Add(MakeShared<FAsset>(FAsset{Name, TEXT("Lights"), Source, Name})); };
	Basic(TEXT("Capsule"), Shape(TEXT("capsule"), TEXT("<capsule><radius>0.25</radius><length>0.5</length></capsule>"), 1, 0.08));
	Basic(TEXT("Cone"), Shape(TEXT("cone"), TEXT("<cone><radius>0.5</radius><length>1</length></cone>"), 1, 0.1));
	Basic(TEXT("Ellipsoid"), Shape(TEXT("ellipsoid"), TEXT("<ellipsoid><radii>0.5 0.35 0.25</radii></ellipsoid>"), 0.5, 0.08));
	Basic(TEXT("Plane"), TEXT("<sdf version='1.9'><model name='plane'><static>true</static><link name='link'><collision name='collision'><geometry><plane><size>10 10</size></plane></geometry></collision>"
		"<visual name='visual'><geometry><plane><size>10 10</size></plane></geometry><material><diffuse>0.6 0.6 0.6 1</diffuse></material></visual></link></model></sdf>"));
	Basic(TEXT("Cylinder"), Shape(TEXT("cylinder"), TEXT("<cylinder><radius>0.5</radius><length>1</length></cylinder>"), 1, 0.1458));
	// The light stands free of the parts, which would keep it in otherwise.
	Light(TEXT("Lamp"), TEXT("<sdf version='1.9'><model name='lamp'><static>true</static><link name='link'>"
		"<visual name='foot'><pose>0 0 0.02 0 0 0</pose><geometry><cylinder><radius>0.15</radius><length>0.04</length></cylinder></geometry>"
		"<material><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>"
		"<visual name='post'><pose>0 0 0.7 0 0 0</pose><geometry><cylinder><radius>0.015</radius><length>1.4</length></cylinder></geometry>"
		"<material><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>"
		"<collision name='post'><pose>0 0 0.7 0 0 0</pose><geometry><cylinder><radius>0.03</radius><length>1.4</length></cylinder></geometry></collision>"
		"<light name='light' type='point'><pose>0 0 1.5 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>1</intensity>"
		"<diffuse>1 0.85 0.65 1</diffuse><attenuation><range>20</range></attenuation></light></link></model></sdf>"));
	Light(TEXT("Street lamp"), TEXT("<sdf version='1.9'><model name='street_lamp'><static>true</static><link name='link'>"
		"<visual name='post'><pose>0 0 3 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>6</length></cylinder></geometry>"
		"<material><diffuse>0.15 0.16 0.17 1</diffuse></material></visual>"
		"<collision name='post'><pose>0 0 3 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>6</length></cylinder></geometry></collision>"
		"<visual name='head'><pose>0.6 0 6 0 0 0</pose><geometry><box><size>1.4 0.25 0.1</size></box></geometry>"
		"<material><diffuse>0.15 0.16 0.17 1</diffuse></material></visual>"
		"<light name='light' type='spot'><pose>1 0 5.9 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>10</intensity>"
		"<diffuse>1 0.85 0.65 1</diffuse><direction>0 0 -1</direction><attenuation><range>25</range></attenuation>"
		"<spot><inner_angle>1</inner_angle><outer_angle>2.2</outer_angle><falloff>1</falloff></spot></light></link></model></sdf>"));
	Light(TEXT("Spot light"), TEXT("<sdf version='1.9'><model name='spot_light'><static>true</static><link name='link'>"
		"<visual name='case'><pose>0 0 3 0 0 0</pose><geometry><cylinder><radius>0.09</radius><length>0.2</length></cylinder></geometry><material><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>"
		"<light name='light' type='spot'><pose>0 0 2.88 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>6</intensity><diffuse>1 1 1 1</diffuse><direction>0 0 -1</direction>"
		"<attenuation><range>20</range></attenuation><spot><inner_angle>0.6</inner_angle><outer_angle>1.0</outer_angle><falloff>1</falloff></spot></light></link></model></sdf>"));
	// What PX4 can fly: our vehicles, and those that its airframes name.
	TSet<FString> Flying;
	const FString Program = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_HOME"));
	{
		TArray<FString> Frames;
		IFileManager::Get().FindFiles(Frames, *(Program / TEXT("px4/etc/init.d-posix/airframes/*")), true, false);
		for (const FString& F : Frames)
			if (int32 At = F.Find(TEXT("_gz_")); At > 0 && !F.EndsWith(TEXT(".post"))) Flying.Add(F.Mid(At + 4));
	}
	TArray<FString> Mine;
	const FString Own = FPaths::GetPath(UserWorlds()) / TEXT("robots");
	for (const TCHAR* Kind : {TEXT("*.urdf"), TEXT("*.urdf.xacro")}) IFileManager::Get().FindFilesRecursive(Mine, *Own, Kind, true, false, false);
	Mine.Sort();
	for (const FString& File : Mine) Assets.Add(MakeShared<FAsset>(FAsset{FPaths::GetCleanFilename(File), TEXT("My models"), File, FPaths::GetBaseFilename(File)}));
	const FString OwnModels = RobosimUi::UserFolder() / TEXT("models");
	TArray<FString> Folders = ResourceFolders();
	if (!Folders.Contains(OwnModels)) Folders.Insert(OwnModels, 0);
	TSet<FString> Seen;
	for (const FString& Folder : Folders)
	{
		TArray<FString> Names;
		IFileManager::Get().FindFiles(Names, *(Folder / TEXT("*")), false, true);
		Names.Sort();
		for (const FString& Name : Names)
		{
			// The first folder on the path wins, as it does in Gazebo.
			const FString Here = Folder / Name;
			if (!FPaths::FileExists(Here / TEXT("model.config")) || Seen.Contains(Name)) continue;
			Seen.Add(Name);
			TSharedRef<FAsset> A = MakeShared<FAsset>(FAsset{Name, Folder == OwnModels ? TEXT("My models") : TEXT("Robots and parts"), Folder == OwnModels ? Here / TEXT("model.sdf") : TEXT("model://") + Name});
			A->Title = Name.Replace(TEXT("_"), TEXT(" "));
			if (const FString Small = Here / TEXT("thumbnails/1.jpg"); FPaths::FileExists(Small)) A->Picture = Small;
			else if (const FString First = Here / TEXT("thumbnails/1.png"); FPaths::FileExists(First)) A->Picture = First;
			A->bFlies = FPaths::FileExists(Here / TEXT("px4.params")) || Flying.Contains(Name);
			FString Read;
			// PX4's numbers for its aeroplane and its aeroplanes that rise like a drone.
			if (FFileHelper::LoadFileToString(Read, *(Here / TEXT("px4.params")))) A->bWings = Read.Contains(TEXT("AIRFRAME=4003")) || Read.Contains(TEXT("AIRFRAME=4004"));
			else A->bWings = Name.Contains(TEXT("plane")) || Name.Contains(TEXT("cessna")) || Name.Contains(TEXT("vtol"));
			TSharedPtr<FJsonObject> About;
			if (FFileHelper::LoadFileToString(Read, *(Here / TEXT("library.json"))) && FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Read), About) && About)
			{
				About->TryGetStringField(TEXT("title"), A->Title);
				if (Folder != OwnModels) About->TryGetStringField(TEXT("group"), A->Group);
				const TArray<TSharedPtr<FJsonValue>>* Size = nullptr;
				double Triangles = 0;
				About->TryGetNumberField(TEXT("place"), A->Place);
				if (About->TryGetArrayField(TEXT("size"), Size) && Size->Num() == 3)
					A->About = FString::Printf(TEXT("%.4g x %.4g x %.4g m"), (*Size)[0]->AsNumber(), (*Size)[1]->AsNumber(), (*Size)[2]->AsNumber());
				if (About->TryGetNumberField(TEXT("triangles"), Triangles)) A->About += FString::Printf(TEXT(", %.0f triangles"), Triangles);
			}
			if (A->bFlies && FFileHelper::LoadFileToString(Read, *(Here / TEXT("model.config"))))
			{
				FString Rest, Said;
				if (Read.Split(TEXT("<description>"), nullptr, &Rest) && Rest.Split(TEXT("</description>"), &Said, nullptr)) A->About = Said.TrimStartAndEnd();
			}
			if (A->bFlies && Folder != OwnModels) A->Group = FPaths::FileExists(Here / TEXT("px4.params")) ? TEXT("Vehicles") : TEXT("Vehicles of PX4");
			Assets.Add(A);
		}
	}
	// The groups in the order in which people look for them; within one by the title.
	static const TArray<FString> Order = {TEXT("Vehicles"), TEXT("My models"), TEXT("Shapes"), TEXT("Lights"), TEXT("Cars"), TEXT("Houses"), TEXT("Apartments"), TEXT("Public"), TEXT("Work"), TEXT("Farm"), TEXT("Roads"),
		TEXT("Street"), TEXT("Signs"), TEXT("Fences"), TEXT("Trees"), TEXT("Plants"), TEXT("Rocks"), TEXT("Garden"), TEXT("Power"), TEXT("Works"), TEXT("Building site"), TEXT("Robotics"),
		TEXT("Vehicles of PX4"), TEXT("Robots and parts"), TEXT("Parts of worlds")};
	const auto Place = [](const FAsset& A) { const int32 I = Order.Find(A.Group); return I == INDEX_NONE ? Order.Num() - 2 : I; };
	Assets.StableSort([&](const TSharedPtr<FAsset>& A, const TSharedPtr<FAsset>& B)
	{
		const int32 P = Place(*A), Q = Place(*B);
		return P != Q ? P < Q : A->Group == TEXT("Shapes") || A->Group == TEXT("Lights") ? false : A->Place != B->Place ? A->Place < B->Place : A->Title.Compare(B->Title) < 0;
	});
}

TArray<FString> FRobosimEditor::Worlds() const
{
	TArray<FString> Folders = {UserWorlds(), FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("../worlds"))}, Found;
	Folders.Append(ResourceFolders());
	TSet<FString> Seen; // of one name the first counts, as for models
	for (const FString& Folder : Folders)
	{
		TArray<FString> Files;
		IFileManager::Get().FindFiles(Files, *(Folder / TEXT("*.sdf")), true, false);
		Files.Sort();
		for (const FString& File : Files)
		{
			FString Content;
			if (FFileHelper::LoadFileToString(Content, *(Folder / File)) && Content.Contains(TEXT("<world")) && (Folder == Folders[0] || !Seen.Contains(File))) Found.AddUnique(Folder / File), Seen.Add(File);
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
	ROBOSIM_LOG(Display, TEXT("Editor: %s"), *What);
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
	ReadAgain = FPlatformTime::Seconds() + 0.4;
}

void FRobosimEditor::Redo()
{
	if (Undone.IsEmpty() || Grabbed != EHandle::None) return;
	FChange Next = Undone.Pop();
	Next.Redo();
	Say(TEXT("Redone: ") + Next.Label);
	Done.Add(MoveTemp(Next));
	ReadAgain = FPlatformTime::Seconds() + 0.4;
}

// Selection

TArray<FString> FRobosimEditor::Selection() const
{
	TArray<FString> All = Others;
	if (!Selected.IsEmpty()) All.Insert(Selected, 0);
	return All;
}

void FRobosimEditor::Select(const FString& Name, bool bToggle)
{
	if (!bToggle)
	{
		Selected = Name;
		Others.Reset();
	}
	else if (Name.IsEmpty()) return;
	else if (Selected == Name)
	{
		Selected = Others.Num() ? Others.Pop() : FString();
	}
	else if (!Others.Remove(Name))
	{
		if (!Selected.IsEmpty()) Others.Add(Selected);
		Selected = Name;
	}
}

// Models as a group

FRobosimEditor::FKeptList FRobosimEditor::Keep() const
{
	FKeptList List = MakeShared<TArray<FKept>, ESPMode::ThreadSafe>();
	FTransform At;
	for (const FString& Name : Selection())
		if (Pose(Name, At)) List->Add({Name, FString(), At});
	return List;
}

FString FRobosimEditor::ReadTexts(const FRobosimApi& Api, rs_world* W, TArray<FKept>& Kept)
{
	for (FKept& M : Kept)
	{
		char Error[512] = "";
		const rs_id Id = IdOf(Api, W, M.Name);
		TArray<char> Buffer;
		Buffer.SetNumZeroed(Api.rs_model_sdf(W, Id, nullptr, 0, Error, sizeof Error) + 1);
		if (Buffer.Num() < 2 || !Api.rs_model_sdf(W, Id, Buffer.GetData(), Buffer.Num(), Error, sizeof Error)) return Text(Error);
		M.Sdf = UTF8_TO_TCHAR(Buffer.GetData());
	}
	return FString();
}

void FRobosimEditor::Spawn(FKeptList Models, TFunction<void()> Then)
{
	const TSharedRef<FString, ESPMode::ThreadSafe> Remark = MakeShared<FString, ESPMode::ThreadSafe>();
	Edit([Models, Remark](const FRobosimApi& Api, rs_world* W)
	{
		for (FKept& M : *Models)
		{
			char Error[512] = "";
			const rs_pose At = RobosimFrames::Pose(M.At);
			const rs_id Id = Api.rs_spawn(W, TCHAR_TO_UTF8(*M.Sdf), M.Name.IsEmpty() ? nullptr : TCHAR_TO_UTF8(*M.Name), &At, Error, sizeof Error);
			if (!Id) return Text(Error);
			M.Name = NameOf(Api, W, Id);
			if (Error[0]) *Remark = Text(Error);
		}
		return FString();
	}, [this, Models, Remark, Then = MoveTemp(Then)]
	{
		Select(FString());
		for (const FKept& M : *Models) Select(M.Name, true);
		if (Then) Then();
		if (!Remark->IsEmpty()) Say(*Remark, true);
	});
}

void FRobosimEditor::Remove(FKeptList Models)
{
	Edit([Models](const FRobosimApi& Api, rs_world* W)
	{
		for (const FKept& M : *Models)
		{
			char Error[512] = "";
			if (Api.rs_remove(W, IdOf(Api, W, M.Name), Error, sizeof Error)) return Text(Error);
		}
		return FString();
	});
}

void FRobosimEditor::Replace(FKeptList Models)
{
	Edit([Models](const FRobosimApi& Api, rs_world* W)
	{
		TArray<FKept> Old = *Models;
		const FString Unread = ReadTexts(Api, W, Old);
		if (!Unread.IsEmpty()) return Unread;
		TArray<rs_entity_pose> Poses;
		Poses.SetNumZeroed(Api.rs_poses(W, nullptr, 0, nullptr));
		Api.rs_poses(W, Poses.GetData(), Poses.Num(), nullptr);
		for (int32 I = 0; I < Old.Num(); ++I)
		{
			char Error[512] = "", Ignored[512] = "";
			const rs_id Id = IdOf(Api, W, Old[I].Name);
			const rs_entity_pose* Where = Poses.FindByPredicate([Id](const rs_entity_pose& P) { return P.id == Id; });
			const FTCHARToUTF8 Name(*Old[I].Name);
			if (!Where || Api.rs_remove(W, Id, Error, sizeof Error)) return Text(Error);
			if (Api.rs_spawn(W, TCHAR_TO_UTF8(*(*Models)[I].Sdf), Name.Get(), &Where->pose, Error, sizeof Error)) continue;
			Api.rs_spawn(W, TCHAR_TO_UTF8(*Old[I].Sdf), Name.Get(), &Where->pose, Ignored, sizeof Ignored);
			return Text(Error);
		}
		return FString();
	});
}

FRobosimEditor::FPoses FRobosimEditor::Together(const FTransform& From, const FTransform& To) const
{
	FPoses All;
	FTransform At;
	for (const FString& Name : Selection())
		if (Pose(Name, At)) All.Emplace(Name, Name == Selected ? To : At.GetRelativeTransform(From) * To);
	return All;
}

void FRobosimEditor::SetPoses(const FPoses& To)
{
	Edit([To](const FRobosimApi& Api, rs_world* W)
	{
		for (const auto& [Name, At] : To)
		{
			char Error[512] = "";
			const rs_pose P = RobosimFrames::Pose(At);
			if (Api.rs_set_pose(W, IdOf(Api, W, Name), &P, Error, sizeof Error)) return Text(Error);
		}
		return FString();
	});
}

namespace
{
	template <typename T>
	FString Named(const TCHAR* What, const T& Models)
	{
		return Models.Num() == 1 ? FString(What) + TEXT(" ") + Models[0].Name : FString::Printf(TEXT("%s %d models"), What, Models.Num());
	}
	FString Named(const TCHAR* What, const TArray<TPair<FString, FTransform>>& Models)
	{
		return Models.Num() == 1 ? FString(What) + TEXT(" ") + Models[0].Key : FString::Printf(TEXT("%s %d models"), What, Models.Num());
	}
}

void FRobosimEditor::Add(const FAsset& Asset, const FVector& Point)
{
	FKeptList One = MakeShared<TArray<FKept>, ESPMode::ThreadSafe>();
	One->Add({FString(), Asset.Source, FTransform(FQuat::Identity, Point)});
	Spawn(One, [this, One] { Did(Named(TEXT("Added"), *One), [this, One] { Remove(One); }, [this, One] { Spawn(One); }); });
}

void FRobosimEditor::AddInView(const FAsset& Asset)
{
	FVector Point;
	if (PointUnder(FVector2D(0.5, 0.6), Point)) Add(Asset, Point);
}

void FRobosimEditor::Remove()
{
	const FKeptList Models = Keep();
	if (Models->IsEmpty() || Grabbed != EHandle::None) return;
	// Without their texts they could not come back, so those are taken first.
	Edit([Models](const FRobosimApi& Api, rs_world* W) { return ReadTexts(Api, W, *Models); }, [this, Models]
	{
		Select(FString());
		Remove(Models);
		Did(Named(TEXT("Removed"), *Models), [this, Models] { Spawn(Models); }, [this, Models] { Remove(Models); });
	});
}

void FRobosimEditor::Duplicate()
{
	const FKeptList Models = Keep();
	if (Models->IsEmpty()) return;
	FBox All(ForceInit);
	for (const FKept& M : *Models)
	{
		const FBox Box = Robots->ModelBox(M.Name);
		if (Box.IsValid) All += Box.TransformBy(M.At);
	}
	const FVector Aside(All.IsValid ? FMath::Clamp(All.GetSize().X + 20.0, 50.0, 1500.0) : 100.0, 0, 0);
	Edit([Models](const FRobosimApi& Api, rs_world* W) { return ReadTexts(Api, W, *Models); }, [this, Models, Aside]
	{
		for (FKept& M : *Models)
		{
			M.Name.Empty(); // its own, with a number
			M.At.AddToTranslation(Aside);
		}
		Spawn(Models, [this, Models] { Did(Named(TEXT("Copied to"), *Models), [this, Models] { Remove(Models); }, [this, Models] { Spawn(Models); }); });
	});
}

void FRobosimEditor::MoveTo(const FTransform& To)
{
	FTransform From;
	if (!Pose(Selected, From)) return;
	const FPoses Old = Together(From, From), New = Together(From, To);
	SetPoses(New);
	Did(Named(TEXT("Moved"), New), [this, Old] { SetPoses(Old); }, [this, New] { SetPoses(New); });
}

void FRobosimEditor::Rewrite(FKeptList Old, FRewrite How, const FString& Label, TFunction<void()> Then)
{
	if (Old->IsEmpty() || Grabbed != EHandle::None) return;
	const FKeptList New = MakeShared<TArray<FKept>, ESPMode::ThreadSafe>(*Old);
	Edit([How = MoveTemp(How), Old, New](const FRobosimApi& Api, rs_world* W)
	{
		const FString Unread = ReadTexts(Api, W, *Old);
		if (!Unread.IsEmpty()) return Unread;
		for (int32 I = 0; I < Old->Num(); ++I)
		{
			char Error[512] = "";
			const TArray<char> Made = How(Api, FTCHARToUTF8(*(*Old)[I].Sdf).Get(), Error);
			if (Made.Num() < 2) return (*Old)[I].Name + TEXT(": ") + Text(Error);
			(*New)[I].Sdf = UTF8_TO_TCHAR(Made.GetData());
		}
		return FString();
	}, [this, Label, Old, New, Then = MoveTemp(Then)]
	{
		Replace(New);
		Did(Named(*Label, *New), [this, Old] { Replace(Old); }, [this, New] { Replace(New); });
		if (Then) Then();
	});
}

void FRobosimEditor::Change(const rs_change& What, const FString& Label)
{
	Rewrite(Keep(), [What](const FRobosimApi& Api, const char* Sdf, char (&Error)[512])
	{
		TArray<char> Out;
		Out.SetNumZeroed(Api.rs_change_sdf(Sdf, &What, nullptr, 0, Error, sizeof Error) + 1);
		if (Out.Num() > 1) Api.rs_change_sdf(Sdf, &What, Out.GetData(), Out.Num(), Error, sizeof Error);
		return Out;
	}, Label);
}

void FRobosimEditor::OpenSettings(const FString& Name)
{
	if (!Name.IsEmpty()) Select(Name);
	const FKeptList Kept = Keep();
	if (Kept->IsEmpty()) return;
	Kept->SetNum(1);
	const TSharedRef<TArray<rs_setting>, ESPMode::ThreadSafe> Found = MakeShared<TArray<rs_setting>, ESPMode::ThreadSafe>();
	const TSharedRef<TArray<rs_part>, ESPMode::ThreadSafe> Pieces = MakeShared<TArray<rs_part>, ESPMode::ThreadSafe>();
	Edit([Kept, Found, Pieces](const FRobosimApi& Api, rs_world* W)
	{
		const FString Unread = ReadTexts(Api, W, *Kept);
		if (!Unread.IsEmpty()) return Unread;
		char Error[512] = "";
		const FTCHARToUTF8 Sdf(*(*Kept)[0].Sdf);
		Found->SetNumZeroed(Api.rs_settings(Sdf.Get(), nullptr, 0, Error, sizeof Error));
		Api.rs_settings(Sdf.Get(), Found->GetData(), Found->Num(), Error, sizeof Error);
		Pieces->SetNumZeroed(Api.rs_parts(Sdf.Get(), nullptr, 0, Error, sizeof Error));
		Api.rs_parts(Sdf.Get(), Pieces->GetData(), Pieces->Num(), Error, sizeof Error);
		return Text(Error);
	}, [this, Kept, Found, Pieces]
	{
		if (SettingsOf != (*Kept)[0].Name) Part.Reset();
		Settings.Reset(), Form.Reset();
		ReadParts(Pieces);
		for (const rs_setting& S : *Found)
		{
			const FString Value = Text(S.value);
			Settings.Add(MakeShared<FSetting>(FSetting{Text(S.path), Text(S.group), Text(S.name), Value, Text(S.about), Value}));
		}
		SettingsOf = (*Kept)[0].Name;
		AddLiveSettings(SettingsOf);
		ChoosePart(Part);
	});
}

namespace
{

	const TCHAR* AboutRadio(const FString& Key)
	{
		static const TMap<FString, const TCHAR*> All = {
			{TEXT("on"), TEXT("Switched on")}, {TEXT("net"), TEXT("Only radios of one net hear each other")}, {TEXT("profile"), TEXT("The module; choosing another one sets all its values")},
			{TEXT("power"), TEXT("Transmitting power, dBm: 20 is 100 mW, 30 is 1 W")}, {TEXT("legal"), TEXT("The most that antenna and power together may have (EIRP), dBm")}, {TEXT("frequency"), TEXT("MHz")},
			{TEXT("bandwidth"), TEXT("Of the channel, MHz")}, {TEXT("bit_rate"), TEXT("Over the air, Mbit/s")}, {TEXT("sensitivity"), TEXT("The weakest signal that still gets through, dBm; lower is better")},
			{TEXT("noise_figure"), TEXT("Noise of the receiver, dB")}, {TEXT("capture"), TEXT("How much stronger the better one of two packets at once must be to get through, dB")}, {TEXT("preamble"), TEXT("Time before the first byte of a packet, microseconds")},
			{TEXT("overhead"), TEXT("Bytes of a packet beside the message")}, {TEXT("sense"), TEXT("Above so many dBm it hears that somebody talks, and waits")}, {TEXT("queue"), TEXT("Packets that can wait; more are lost")},
			{TEXT("delay"), TEXT("In cables and drivers on either side, ms")}, {TEXT("jitter"), TEXT("How much that delay varies, ms")}, {TEXT("relay_hops"), TEXT("Others pass a packet on so many times; 0: nobody does")},
			{TEXT("relay_beyond"), TEXT("Only packets of those who are farther away than so many metres are passed on")}, {TEXT("access"), TEXT("csma: listens first, as WiFi; tdma: in turns, as SiK radios")},
			{TEXT("antenna"), TEXT("dipole or all (the same in all directions)")}, {TEXT("gain"), TEXT("Of the antenna, dBi")}, {TEXT("null"), TEXT("Of a dipole along its axis: how much less it gives, dB")},
			{TEXT("at"), TEXT("Place of the antenna on the model, x,y,z in metres")}, {TEXT("axis"), TEXT("Along which the dipole stands, x,y,z")}, {TEXT("airframe"), TEXT("The body of the vehicle weakens what goes through it")},
			{TEXT("link"), TEXT("Part of the model that carries the antenna")}, {TEXT("address"), TEXT("Its own on the serial or UDP side")}, {TEXT("peer"), TEXT("Talks with this radio only")},
			{TEXT("listen"), TEXT("UDP port that takes in what shall be sent")}, {TEXT("to"), TEXT("HOST:PORT where received data goes")}};
		const TCHAR* const* Found = All.Find(Key);
		return Found ? *Found : TEXT("");
	}

	const TCHAR* AboutLive(const FString& Key)
	{
		static const TMap<FString, const TCHAR*> All = {
			{TEXT("points"), TEXT("Where it drives by itself: X,Y X,Y ... in metres. Or draw it: Route (R)")}, {TEXT("loop"), TEXT("Round and round, or once to the end")}, {TEXT("heeds"), TEXT("Stops before what stands in its way")},
			{TEXT("fov"), TEXT("Angle of view from left to right, degrees")}, {TEXT("focal"), TEXT("Focal length, mm; goes with the angle and the sensor")}, {TEXT("k1"), TEXT("Radial distortion: below 0 a barrel, above 0 a cushion (Brown's model, as in OpenCV)")},
			{TEXT("k2"), TEXT("Radial distortion, 4th order")}, {TEXT("k3"), TEXT("Radial distortion, 6th order")}, {TEXT("p1"), TEXT("Tangential distortion, of a lens that sits askew")}, {TEXT("p2"), TEXT("Tangential distortion")},
			{TEXT("exposure"), TEXT("auto or manual; manual counts with aperture, shutter and ISO")}, {TEXT("f_number"), TEXT("Aperture; small is bright with a short depth of field")}, {TEXT("focus"), TEXT("Distance that is sharp, m; 0 is far away")},
			{TEXT("sensor"), TEXT("Width of the sensor, mm")}, {TEXT("shutter"), TEXT("Time of exposure, s, such as 0.004; blurs what moves")}, {TEXT("iso"), TEXT("Sensitivity; more brings noise")}, {TEXT("ev"), TEXT("Brighter by so many stops")},
			{TEXT("bloom"), TEXT("Glow around bright things, 1 is usual")}, {TEXT("flare"), TEXT("Reflections of the sun in the lens, 1 is usual")}, {TEXT("vignetting"), TEXT("Darker corners, 0 to 1")}, {TEXT("aberration"), TEXT("Coloured edges, pixels at the corner")},
			{TEXT("blur"), TEXT("Out of focus everywhere, pixels")}, {TEXT("rolling"), TEXT("Rolling shutter: seconds from the first row to the last")}, {TEXT("dirt"), TEXT("Dust and smears on the lens, 0 to 1")}, {TEXT("scratches"), TEXT("0 to 1")}, {TEXT("crack"), TEXT("A broken lens, 0 to 1")},
			{TEXT("mist"), TEXT("Fogged up, 0 to 1")}, {TEXT("dead"), TEXT("It sends nothing any more; of a camera: share of dead pixels")}, {TEXT("palette"), TEXT("white_hot, black_hot, ironbow or green")}, {TEXT("gain"), TEXT("auto, or manual from low to high")},
			{TEXT("band"), TEXT("nir, swir (light thrown back), mwir or lwir (heat)")}, {TEXT("low"), TEXT("The darkest temperature with manual gain, \u00b0C")}, {TEXT("high"), TEXT("The brightest temperature with manual gain, \u00b0C")}, {TEXT("netd"), TEXT("Noise, K")}, {TEXT("lamp"), TEXT("Reach of its own infrared lamp, m")},
			{TEXT("speed"), TEXT("Share of the speed that the motor is told, 0 stands still")}, {TEXT("thrust"), TEXT("Share of the thrust that the propeller still gives")}, {TEXT("vibration"), TEXT("Times as rough as a good propeller")},
			{TEXT("stuck"), TEXT("Says the same again and again")}, {TEXT("accel_bias"), TEXT("m/s\u00b2, one number or x,y,z")}, {TEXT("gyro_bias"), TEXT("degrees a second, one number or x,y,z")}, {TEXT("accel_scale"), TEXT("Percent too much, one number or x,y,z")}, {TEXT("gyro_scale"), TEXT("Percent too much")},
			{TEXT("misalignment"), TEXT("Degrees that the sensor is turned against its place")}, {TEXT("accel_range"), TEXT("Most that it can measure, g")}, {TEXT("gyro_range"), TEXT("Most that it can measure, degrees a second")}, {TEXT("accel_drift"), TEXT("m/s\u00b2 for each kelvin away from 25 \u00b0C")},
			{TEXT("gyro_drift"), TEXT("degrees a second for each kelvin away from 25 \u00b0C")}, {TEXT("warms"), TEXT("Kelvin that it gets warmer than the air while it runs")}, {TEXT("accuracy"), TEXT("Error of the place in good conditions, m")}, {TEXT("satellites"), TEXT("Buildings and trees hide satellites")},
			{TEXT("jamming"), TEXT("A jammer, dB: 10 disturbs, 25 leaves nothing")}, {TEXT("spoof"), TEXT("Somebody else's signal: moved by east,north,up in metres")}, {TEXT("delay"), TEXT("Seconds that it is late")}, {TEXT("bias"), TEXT("Too much by so many pascals")}, {TEXT("drift"), TEXT("Pa for each kelvin away from 25 \u00b0C")},
			{TEXT("wander"), TEXT("Slow wandering, Pa")}, {TEXT("airspeed"), TEXT("Share of the dynamic pressure that gets into the case")}, {TEXT("scale"), TEXT("Percent too much")}, {TEXT("blocked"), TEXT("How much the pitot tube is closed, 0 to 1")}, {TEXT("ice"), TEXT("It freezes in clouds and rain below 0 \u00b0C; of a camera: frost on the glass, 0 to 1")},
			{TEXT("heater"), TEXT("Keeps the pitot tube free of ice")}, {TEXT("iron"), TEXT("Magnetic parts nearby, microtesla, x,y,z")}, {TEXT("soft"), TEXT("Soft iron: percent more along x,y,z")}, {TEXT("motors"), TEXT("Field of the motors' currents at full power, microtesla")},
			{TEXT("cells"), TEXT("Lithium cells in series")}, {TEXT("capacity"), TEXT("Ah; set it to give the model a battery")}, {TEXT("charge"), TEXT("0 is empty, 1 is full")}, {TEXT("resistance"), TEXT("Of one cell, milliohm; 0 goes by the capacity")}, {TEXT("temperature"), TEXT("Of the cells, \u00b0C; cold ones are weaker")},
			{TEXT("idle"), TEXT("Power of the electronics, W")}, {TEXT("efficiency"), TEXT("Of motors and controllers")}, {TEXT("push"), TEXT("The motors get weaker with the voltage")},
			{TEXT("kind"), TEXT("auto, none, rotor, engine, motor, fan, hum, siren, beep or file")}, {TEXT("file"), TEXT("A WAV file, for the kind file")}, {TEXT("level"), TEXT("Loudness 1 m away, dB")}, {TEXT("pitch"), TEXT("Times as high")}, {TEXT("loop"), TEXT("Again and again")}};
		const TCHAR* const* Found = All.Find(Key);
		return Found ? *Found : TEXT("");
	}
	constexpr TCHAR Live[] = TEXT("!"); // before the path of a setting that rs_tell takes
}

void FRobosimEditor::AddLiveSettings(const FString& Model)
{
	const auto Ask = [this](const char* What, const FString& Words)
	{
		FString Answer;
		return Robots.IsValid() && Robots->Tell(What, Words, Answer) ? ParseWords(Answer) : TArray<TPair<FString, FString>>();
	};
	const auto Named = [&](const char* What, const TCHAR* Key)
	{
		TArray<FString> Names;
		for (const auto& [K, V] : Ask(What, FString()))
			if (K == Key) V.ParseIntoArrayWS(Names);
		Names.RemoveAll([&](const FString& N) { return !N.StartsWith(Model + TEXT("/")) && !N.StartsWith(Model + TEXT(":")); });
		return Names;
	};
	TArray<TSharedPtr<FSetting>> New;
	const auto Add = [&](const TCHAR* What, const FString& Subject, const FString& Group, const FString& Key, const FString& Value)
	{
		New.Add(MakeShared<FSetting>(FSetting{Live + FString(What) + TEXT("|") + Subject + TEXT("|") + Key, Group, Key, Value, FCString::Strcmp(What, TEXT("radio")) ? AboutLive(Key) : AboutRadio(Key), Value}));
	};
	static const TSet<FString> Told = {TEXT("camera"), TEXT("size"), TEXT("rate"), TEXT("topic")};
	static const TSet<FString> Switches = {TEXT("dead"), TEXT("stuck"), TEXT("satellites"), TEXT("ice"), TEXT("heater")};
	for (const FString& Name : Named("camera", TEXT("cameras")))
		for (const auto& [K, V] : Ask("camera", TEXT("camera=") + Name))
			if (!Told.Contains(K)) Add(TEXT("camera"), TEXT("camera=") + Name, TEXT("Now: camera ") + Name.Mid(Model.Len() + 1), K, V);
	const TArray<FString> Sensors = Named("sensor", TEXT("sensors"));
	for (const FString& Name : Sensors)
	{
		const auto Answer = Ask("sensor", TEXT("sensor=") + Name);
		TArray<FString> Can;
		for (const auto& [K, V] : Answer)
			if (K == TEXT("can")) V.ParseIntoArrayWS(Can);
		for (const FString& Key : Can)
		{
			FString Value = TEXT("0");
			for (const auto& [K, V] : Answer)
				if (K == Key) Value = V;
			if (Switches.Contains(Key)) Value = Value == TEXT("0") ? TEXT("false") : TEXT("true");
			Add(TEXT("sensor"), TEXT("sensor=") + Name, TEXT("Now: errors of ") + Name.Mid(Model.Len() + 1), Key, Value);
		}
	}
	const TArray<FString> Sounds = Named("sound", TEXT("sounds"));
	const auto Battery = Ask("battery", TEXT("model=") + Model);
	if (Battery.Num() || Sensors.Num() || Sounds.Num())
		for (const TCHAR* Key : {TEXT("charge"), TEXT("capacity"), TEXT("cells"), TEXT("temperature")})
		{
			FString Value;
			for (const auto& [K, V] : Battery)
				if (K == Key) Value = V;
			Add(TEXT("battery"), TEXT("model=") + Model, Battery.Num() ? TEXT("Now: battery") : TEXT("Now: battery (it has none)"), Key, Value);
		}
	for (const auto& [Which, State] : Ask("motor", TEXT("model=") + Model))
		if (Which.StartsWith(TEXT("motor")) && FChar::IsDigit(Which[Which.Len() - 1]))
			for (const TCHAR* Key : {TEXT("speed"), TEXT("thrust"), TEXT("vibration")})
			{
				FString Value;
				FParse::Value(*State, *(FString(Key) + TEXT("=")), Value);
				Add(TEXT("motor"), TEXT("model=") + Model + TEXT(" motor=") + Which.Mid(5), TEXT("Now: ") + Which, Key, Value);
			}
	// The radio, with what a data sheet of it says. One that has none gets one by choosing a module.
	const TArray<FString> Radios = Named("radio", TEXT("radios"));
	for (const FString& Name : Radios)
		for (const auto& [K, V] : Ask("radio", TEXT("radio=") + Name))
			if (K != TEXT("name") && K != TEXT("place"))
				Add(TEXT("radio"), TEXT("radio=") + Name, TEXT("Now: ") + Name.Mid(Model.Len() + 1), K, V == TEXT("yes") ? TEXT("true") : V == TEXT("no") ? TEXT("false") : V);
	if (Radios.IsEmpty()) Add(TEXT("radio"), TEXT("model=") + Model, TEXT("Now: radio (it has none)"), TEXT("profile"), FString());
	if (CanDrive())
		for (const TCHAR* Key : {TEXT("speed"), TEXT("loop"), TEXT("heeds"), TEXT("points")})
		{
			FString Value;
			for (const auto& [K, V] : Ask("route", TEXT("model=") + Model))
				if (K == Key) Value = V == TEXT("yes") ? TEXT("true") : V == TEXT("no") ? TEXT("false") : V;
			Add(TEXT("route"), TEXT("model=") + Model, TEXT("Now: way that it drives"), Key, Value);
		}
	FString Kind = TEXT("none"), Rest;
	if (Sounds.Num()) Sounds[0].Split(TEXT(":"), &Rest, &Kind);
	for (const TCHAR* Key : {TEXT("kind"), TEXT("level"), TEXT("pitch"), TEXT("file")})
		Add(TEXT("sound"), TEXT("model=") + Model, TEXT("Now: sound"), Key, FCString::Strcmp(Key, TEXT("kind")) ? FString() : Kind);
	Settings.Insert(New, 0);
}

void FRobosimEditor::TellAll(const TArray<TPair<FString, FString>>& Words)
{
	for (const auto& [What, All] : Words) Tell(TCHAR_TO_UTF8(*What), All);
}

void FRobosimEditor::ApplySettings()
{
	const FKeptList Old = Keep();
	Old->RemoveAll([&](const FKept& K) { return K.Name != SettingsOf; });
	TArray<TPair<FString, FString>> Changes;
	// What rs_tell takes, by the thing that it is about: first how it was, then how it will be.
	TArray<TPair<FString, FString>> Was, Will;
	const auto Quoted = [](const FString& V) { return TEXT("\"") + V + TEXT("\""); };
	TArray<TSharedPtr<FSetting>> Everything = Settings;
	for (const TSharedPtr<FSetting>& S : Form) Everything.AddUnique(S);
	// Names last, and shapes: the paths of the others stay right until then.
	Everything.StableSort([](const TSharedPtr<FSetting>& A, const TSharedPtr<FSetting>& B) { return A->Path.Contains(TEXT("#")) < B->Path.Contains(TEXT("#")); });
	for (const TSharedPtr<FSetting>& S : Everything)
	{
		if (!S->Changed()) continue;
		if (!S->Path.StartsWith(Live)) { Changes.Emplace(S->Path, S->New); continue; }
		TArray<FString> Words;
		S->Path.Mid(1).ParseIntoArray(Words, TEXT("|"));
		if (Words.Num() != 3) continue;
		const auto Same = [&](const TPair<FString, FString>& W) { return W.Key == Words[0] && W.Value.StartsWith(Words[1] + TEXT(" ")); };
		int32 At = Will.IndexOfByPredicate(Same);
		if (At == INDEX_NONE)
		{
			At = Will.Emplace(Words[0], Words[1] + TEXT(" "));
			Was.Emplace(Words[0], Words[1] + TEXT(" "));
			// A sound is told as a whole.
			if (Words[0] == TEXT("sound") && Words[2] != TEXT("kind"))
				for (const TSharedPtr<FSetting>& K : Settings)
					if (K->Path == Live + FString(TEXT("sound|")) + Words[1] + TEXT("|kind")) Will[At].Value += TEXT("kind=") + K->New + TEXT(" "), Was[At].Value += TEXT("kind=") + K->Value + TEXT(" ");
		}
		if (!S->New.IsEmpty()) Will[At].Value += Words[2] + TEXT("=") + Quoted(S->New) + TEXT(" ");
		if (!S->Value.IsEmpty()) Was[At].Value += Words[2] + TEXT("=") + Quoted(S->Value) + TEXT(" ");
	}
	if (Will.Num())
	{
		// A model that is made anew by the other changes has to be there first.
		FTimerHandle Soon;
		if (Changes.Num() && Robots.IsValid()) Robots->GetWorld()->GetTimerManager().SetTimer(Soon, [Weak = AsWeak(), Will] { if (const auto E = Weak.Pin()) E->TellAll(Will); }, 0.7f, false);
		else
		{
			bError = false;
			TellAll(Will);
			if (bError) return; // it stands in the status line; the panel stays open
			Did(TEXT("Changed settings"), [=, this] { TellAll(Was); }, [=, this] { TellAll(Will); });
			OpenSettings(SettingsOf);
		}
	}
	if (Old->IsEmpty() || Changes.IsEmpty()) return;
	const FString Label = Changes.Num() == 1 ? TEXT("Changed a setting") : FString::Printf(TEXT("Changed %d settings"), Changes.Num());
	Rewrite(Old, [Changes](const FRobosimApi& Api, const char* Sdf, char (&Error)[512])
	{
		TArray<char> Now(Sdf, FCStringAnsi::Strlen(Sdf) + 1);
		for (const auto& [Path, Value] : Changes)
		{
			const FTCHARToUTF8 At(*Path), To(*Value);
			TArray<char> Out;
			Out.SetNumZeroed(Api.rs_set_setting(Now.GetData(), At.Get(), To.Get(), nullptr, 0, Error, sizeof Error) + 1);
			if (Out.Num() < 2) return Out;
			Api.rs_set_setting(Now.GetData(), At.Get(), To.Get(), Out.GetData(), Out.Num(), Error, sizeof Error);
			Now = MoveTemp(Out);
		}
		return Now;
	}, Label, [this] { OpenSettings(SettingsOf); });
}

bool FRobosimEditor::HasLamps() const
{
	if (Robots.IsValid())
		for (const FString& Name : Selection())
			if (Robots->HasLamps(Name)) return true;
	return false;
}

// The sun

bool FRobosimEditor::SunAngles(double& Height, double& Direction) const
{
	FVector Way; // of the light, as in SDF
	if (!Robots.IsValid() || !Robots->SunWay(Way)) return false;
	Height = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(-Way.Z, -1.0, 1.0)));
	Direction = FMath::RadiansToDegrees(FMath::Atan2(-Way.Y, -Way.X));
	return true;
}

void FRobosimEditor::SetSun(double Height, double Direction)
{
	const double H = FMath::DegreesToRadians(Height), D = FMath::DegreesToRadians(Direction);
	const FVector Way(-FMath::Cos(H) * FMath::Cos(D), -FMath::Cos(H) * FMath::Sin(D), -FMath::Sin(H));
	bSunUnderWay = true;
	Edit([this, Way](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const double V[3] = {Way.X, Way.Y, Way.Z};
		const bool bFailed = Api.rs_set_sun(W, V, Error, sizeof Error) != 0;
		return bFailed ? Text(Error) : FString();
	}, [this] { bSunUnderWay = false; });
}

void FRobosimEditor::TurnSun(double Height, double Direction)
{
	if (!bSunUnderWay) SetSun(Height, Direction);
}

void FRobosimEditor::SunTurned(double FromHeight, double FromDirection, double Height, double Direction)
{
	SetSun(Height, Direction);
	Did(TEXT("Turned the sun"), [=, this] { SetSun(FromHeight, FromDirection); }, [=, this] { SetSun(Height, Direction); });
}

// The weather

void FRobosimEditor::SetWeather(const rs_weather& To)
{
	bWeatherUnderWay = true;
	Edit([To](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const bool bFailed = Api.rs_set_weather(W, &To, Error, sizeof Error) != 0;
		return bFailed ? Text(Error) : FString();
	}, [this] { bWeatherUnderWay = false; });
}

void FRobosimEditor::ChangeWeather(const rs_weather& To)
{
	if (!bWeatherUnderWay) SetWeather(To);
}

void FRobosimEditor::WeatherChanged(const rs_weather& From, const rs_weather& To)
{
	SetWeather(To);
	Did(TEXT("Changed the weather"), [=, this] { SetWeather(From); }, [=, this] { SetWeather(To); });
}

void FRobosimEditor::SetWind(const rs_wind& To)
{
	bWindUnderWay = true;
	Edit([To](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const bool bFailed = Api.rs_set_wind(W, &To, Error, sizeof Error) != 0;
		return bFailed ? Text(Error) : FString();
	}, [this] { bWindUnderWay = false; });
}

void FRobosimEditor::ChangeWind(const rs_wind& To)
{
	if (!bWindUnderWay) SetWind(To);
}

void FRobosimEditor::WindChanged(const rs_wind& From, const rs_wind& To)
{
	SetWind(To);
	Did(TEXT("Changed the wind"), [=, this] { SetWind(From); }, [=, this] { SetWind(To); });
}

void FRobosimEditor::Gust(double Strength, double Duration)
{
	Edit([=](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		const bool bFailed = Api.rs_gust(W, Strength, Duration, Error, sizeof Error) != 0;
		return bFailed ? Text(Error) : FString();
	});
	Say(FString::Printf(TEXT("A gust of %.0f m/s"), Strength));
}

FString FRobosimEditor::Tell(const char* What, const FString& Words)
{
	FString Answer;
	if (!Robots.IsValid() || Robots->Tell(What, Words, Answer)) return Answer;
	if (!Answer.IsEmpty()) Say(Answer, true);
	return FString();
}

void FRobosimEditor::Told(const char* What, const FString& From, const FString& To, const FString& Label)
{
	Did(Label, [=, this] { Tell(What, From); }, [=, this] { Tell(What, To); });
}

TArray<FString> FRobosimEditor::Skies(FString* Which) const
{
	TArray<FString> Names;
	FString Answer, Rest;
	if (!Robots.IsValid() || !Robots->Tell("weather", FString(), Answer)) return Names;
	if (Which && Answer.Split(TEXT("sky="), nullptr, &Rest)) Rest.Split(TEXT(" "), Which, nullptr);
	if (Answer.Split(TEXT("skies=\""), nullptr, &Rest)) Rest.LeftChop(1).ParseIntoArrayWS(Names);
	return Names;
}

void FRobosimEditor::SetSky(const FString& Name)
{
	const rs_weather Weather = GetWeather();
	const rs_wind Wind = GetWind();
	const FString Temperature = Tell("temperature");
	if (Tell("weather", TEXT("sky=") + Name).IsEmpty()) return;
	Did(TEXT("Changed the sky"), [=, this]
	{
		SetWeather(Weather);
		SetWind(Wind);
		if (!Temperature.IsEmpty()) Tell("temperature", Temperature);
	}, [=, this] { Tell("weather", TEXT("sky=") + Name); });
}

TArray<FString> FRobosimEditor::Clouds(TArray<FString>& There, bool& bAuto) const
{
	TArray<FString> Names, Set;
	FString Answer, Left, Rest;
	There.Reset();
	if (!Robots.IsValid() || !Robots->Tell("clouds", FString(), Answer) || !Answer.Split(TEXT(" kinds=\""), &Left, &Rest)) return Names;
	Rest.LeftChop(1).ParseIntoArrayWS(Names);
	Left.ParseIntoArrayWS(Set);
	bAuto = Set.Contains(TEXT("auto=yes"));
	for (const FString& Word : Set)
		if (FString Key; Word.Split(TEXT("="), &Key, nullptr) && Names.Contains(Key)) There.Add(Key);
	return Names;
}

void FRobosimEditor::ToggleCloud(const FString& Kind)
{
	const FString Was = Tell("clouds");
	TArray<FString> Words, Keep;
	Was.Left(Was.Find(TEXT(" kinds="))).ParseIntoArrayWS(Words);
	const auto High = [](const FString& Name) { return Name.StartsWith(TEXT("cirr")) || Name.StartsWith(TEXT("contrails")); };
	bool bAuto = true, bThere = false;
	for (const FString& Word : Words)
	{
		if (Word.StartsWith(TEXT("auto="))) bAuto = Word == TEXT("auto=yes");
		else if (Word.StartsWith(Kind + TEXT("=")) || Word.StartsWith(Kind + TEXT("."))) bThere = true;
		else if (!Word.StartsWith(TEXT("pattern=")) && !(High(Kind) && High(Word))) Keep.Add(Word); // there is one high kind at a time
	}
	const FString From = bAuto ? FString(TEXT("auto=yes")) : FString::Join(Words, TEXT(" ")).Replace(TEXT("auto=no "), TEXT(""));
	if (!Kind.IsEmpty() && !bThere) Keep.Add(Kind);
	const FString To = Kind.IsEmpty() || Keep.IsEmpty() ? FString(TEXT("auto=yes")) : FString::Join(Keep, TEXT(" "));
	if (!Tell("clouds", To).IsEmpty()) Told("clouds", From, To, TEXT("Changed the clouds"));
}

TArray<FString> FRobosimEditor::WindRecords()
{
	TArray<FString> Folders, Names;
	FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_WIND_PATH")).ParseIntoArray(Folders, TEXT(":"));
	Folders.Insert(FPlatformMisc::GetEnvironmentVariable(TEXT("HOME")) / TEXT("robosim/wind"), 0);
	for (const FString& Folder : Folders)
	{
		TArray<FString> Files;
		IFileManager::Get().FindFiles(Files, *(Folder / TEXT("*.csv")), true, false);
		Files.Sort();
		for (const FString& File : Files) Names.AddUnique(FPaths::GetBaseFilename(File));
	}
	return Names;
}

void FRobosimEditor::TogglePause()
{
	if (Grabbed != EHandle::None || !Robots.IsValid()) return;
	const bool bPause = !Robots->IsPaused();
	Edit([bPause](const FRobosimApi& Api, rs_world* W) { Api.rs_set_paused(W, bPause); return FString(); });
	Say(bPause ? TEXT("Paused") : TEXT("Running"));
}

void FRobosimEditor::StepOnce(int32 Steps)
{
	if (!Robots.IsValid() || !Robots->IsPaused()) return;
	Edit([Steps](const FRobosimApi& Api, rs_world* W)
	{
		Api.rs_set_paused(W, 0);
		const int Failed = Api.rs_step(W, Steps);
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
	if (Path.EndsWith(TEXT(".urdf")) || Path.EndsWith(TEXT(".xacro"))) // a robot comes into this world
	{
		Dialog = EDialog::None;
		AddInView({FPaths::GetBaseFilename(Path), FString(), Path});
		return;
	}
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
	Select(FString());
	bSunUnderWay = bWeatherUnderWay = false;
	Grabbed = EHandle::None;
	bPoseUnderWay = bPoseWaiting = bResume = false;
	SavedPath = FPaths::IsUnderDirectory(Path, UserWorlds()) ? Path : FString();
	Dialog = EDialog::None;
	Topics->CloseAll();
	Hands.Forget();
	Insight.Forget();
	CloseSettings();
	if (!CollectFolder.IsEmpty() && Robots.IsValid()) Robots->Collect(false);
	CollectFolder.Reset(); // the world that closes writes the rest
	Robots->OpenWorld(Path);
	OpenedAnother(Path);
	Say(TEXT("Opened ") + Path);
}

void FRobosimEditor::ToggleView(const FString& Topic)
{
	for (const auto& V : Topics->Views())
		if (V->Topic == Topic && !V->Recording.IsEmpty()) ToggleRecording(*V);
	const FString Error = Topics->Toggle(Topic);
	if (!Error.IsEmpty()) return Say(Error, true);
	for (const auto& V : Topics->Views())
		if (V->Topic == Topic) V->Camera = CameraOf(Topic);
}

void FRobosimEditor::ReadSights()
{
	const double Time = FPlatformTime::Seconds();
	for (const auto& V : Topics->Views())
	{
		if (V->Camera.IsEmpty() || Time < V->Asked + 0.5) continue;
		V->Asked = Time, V->Angle = V->Tall = 0;
		FString Answer;
		if (!Robots->Tell("camera", TEXT("camera=") + V->Camera, Answer)) continue;
		for (const auto& [K, Value] : ParseWords(Answer))
			if (FString Wide, High; K == TEXT("fov")) V->Angle = FCString::Atod(*Value);
			else if (K == TEXT("size") && Value.Split(TEXT("x"), &Wide, &High)) V->Tall = FCString::Atod(*High) / FMath::Max(FCString::Atod(*Wide), 1.0);
	}
}

TArray<FVector> FRobosimEditor::Sight(const FRobosimViews::FView& View) const
{
	const FTransform* At = Robots.IsValid() && !View.Camera.IsEmpty() ? Robots->PoseOfId(Robots->IdOfSensor(View.Camera)) : nullptr;
	if (!At || View.Angle <= 0 || View.Angle > 170) return {}; // a fisheye sees no pyramid
	FString Model;
	View.Camera.Split(TEXT("/"), &Model, nullptr);
	const double Far = FMath::Clamp(Robots->ModelBox(Model).GetSize().GetMax() * 2.5, 100.0, 1000.0), Side = Far * FMath::Tan(FMath::DegreesToRadians(View.Angle / 2)), Up = Side * View.Tall;
	TArray<FVector> Out{At->GetLocation()};
	for (const auto& [Y, Z] : {TPair<int, int>(-1, 1), TPair<int, int>(1, 1), TPair<int, int>(1, -1), TPair<int, int>(-1, -1)})
		Out.Add(At->GetLocation() + At->GetRotation().RotateVector(FVector(Far, Y * Side, Z * Up)));
	return Out;
}

FString FRobosimEditor::CameraOf(const FString& Topic) const
{
	FString Answer;
	if (!Robots.IsValid() || !Robots->Tell("camera", FString(), Answer)) return FString();
	TArray<FString> Names;
	for (const auto& [K, V] : ParseWords(Answer))
		if (K == TEXT("cameras")) V.ParseIntoArrayWS(Names);
	for (const FString& Name : Names)
		if (Robots->Tell("camera", TEXT("camera=") + Name, Answer))
			for (const auto& [K, V] : ParseWords(Answer))
				if (K == TEXT("topic") && (V == Topic || V + TEXT("/colored") == Topic || V + TEXT("/image") == Topic)) return Name;
	return FString();
}

void FRobosimEditor::ToggleRecording(FRobosimViews::FView& View)
{
	if (!View.Recording.IsEmpty())
	{
		const FString File = View.Recording;
		View.Recording.Reset();
		if (!Tell("video", TEXT("stop=\"") + File + TEXT("\"")).IsEmpty()) Say(TEXT("Recorded ") + File);
		return;
	}
	FString Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_VIDEOS"));
	if (Folder.IsEmpty()) Folder = FPaths::GetPath(UserWorlds()) / TEXT("videos");
	IFileManager::Get().MakeDirectory(*Folder, true);
	const FString File = Folder / View.Camera.Replace(TEXT("/"), TEXT("_")) + FDateTime::Now().ToString(TEXT("_%Y%m%d_%H%M%S.mp4"));
	if (Tell("video", FString::Printf(TEXT("camera=\"%s\" to=\"%s\" sound=yes"), *View.Camera, *File)).IsEmpty()) return;
	View.Recording = File;
	Say(TEXT("Recording into ") + File);
}

void FRobosimEditor::ShowAddress(const FRobosimViews::FView& View)
{
	FString Server;
	const auto Look = [&](const FString& Answer)
	{
		for (const auto& [K, V] : ParseWords(Answer))
			if (K == TEXT("server")) Server = V;
	};
	Look(Tell("video"));
	if (Server == TEXT("no")) Look(Tell("video", TEXT("listen=127.0.0.1 port=8554")));
	if (Server.IsEmpty() || Server == TEXT("no")) return;
	const FString Address = Server + View.Camera;
	FPlatformApplicationMisc::ClipboardCopy(*Address);
	Say(FString::Printf(TEXT("%s (H.264; add /h265, /mjpeg or /raw), in a browser %s.mjpeg. Copied."), *Address, *Address.Replace(TEXT("rtsp:"), TEXT("http:"))));
}

void FRobosimEditor::ToggleSound()
{
	bSound = !bSound;
	Tell("sound", bSound ? TEXT("on=yes") : TEXT("on=no"));
}

void FRobosimEditor::ToggleCollect()
{
	if (!CollectFolder.IsEmpty())
	{
		const FString Folder = CollectFolder;
		const int64 Kept = Collected();
		CollectFolder.Reset();
		Robots->Collect(false);
		Edit([](const FRobosimApi& Api, rs_world* W)
		{
			char Error[512] = "";
			return Api.rs_collect(W, nullptr, 0, Error, sizeof Error) ? Text(Error) : FString();
		}, [this, Folder, Kept] { Say(FString::Printf(TEXT("%lld pictures or more in %s"), Kept, *Folder)); });
		return;
	}
	FString Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_DATASETS"));
	if (Folder.IsEmpty()) Folder = FPaths::GetPath(UserWorlds()) / TEXT("datasets");
	Folder /= FPaths::GetBaseFilename(Robots->GetWorldFile()) + FDateTime::Now().ToString(TEXT("_%Y%m%d_%H%M%S"));
	Edit([Folder](const FRobosimApi& Api, rs_world* W)
	{
		char Error[512] = "";
		return Api.rs_collect(W, TCHAR_TO_UTF8(*Folder), 0.5, Error, sizeof Error) ? Text(Error) : FString();
	}, [this, Folder]
	{
		CollectFolder = Folder;
		Robots->Collect(true);
		const bool bCameras = Robots->GetRunner() && Robots->GetApi().rs_cameras(Robots->GetRunner()->World(), nullptr, 0) > 0;
		Say(bCameras ? TEXT("Keeping a picture of every camera each 0.5 s in ") + Folder : FString(TEXT("There is no camera in this world yet: add a robot that has one")), !bCameras);
	});
}

int64 FRobosimEditor::Collected() const
{
	const rs_world* W = !CollectFolder.IsEmpty() && Robots.IsValid() && Robots->GetRunner() ? Robots->GetRunner()->World() : nullptr;
	return W ? int64(Robots->GetApi().rs_collected(W)) : -1;
}

void FRobosimEditor::SaveCurves(const FString& Topic)
{
	const TSharedPtr<FRobosimViews::FView>* View = Topics->Views().FindByPredicate([&](const TSharedPtr<FRobosimViews::FView>& V) { return V->Topic == Topic; });
	if (!View || (*View)->Curves.IsEmpty()) return;
	FString Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_CURVES"));
	if (Folder.IsEmpty()) Folder = FPaths::GetPath(UserWorlds()) / TEXT("curves");
	const FString File = Folder / Topic.Mid(1).Replace(TEXT("/"), TEXT("_")) + FDateTime::Now().ToString(TEXT("_%Y%m%d_%H%M%S.csv"));
	const bool bSaved = FFileHelper::SaveStringToFile(Topics->Table(**View), *File);
	Say((bSaved ? TEXT("Saved ") : TEXT("Cannot write ")) + File, !bSaved);
}

bool FRobosimEditor::Key(const FKey& K, bool bCtrl, bool bShift)
{
	if (bCtrl)
	{
		if (K == EKeys::Z) bShift ? Redo() : Undo();
		else if (K == EKeys::Y) Redo();
		else if (K == EKeys::D) Duplicate();
		else if (K == EKeys::C) Copy();
		else if (K == EKeys::V) Paste();
		else if (K == EKeys::S) SaveOrAsk();
		else if (K == EKeys::O) Dialog = EDialog::Open;
		else return false;
		return true;
	}
	if (Hands.Steers(K)) return true; // Tick looks at what is held
	if (K == EKeys::W) Mode = EMode::Move;
	else if (K == EKeys::E) Mode = EMode::Turn;
	else if (K == EKeys::F) Focus();
	else if (K == EKeys::T) bTopics = !bTopics;
	else if (K == EKeys::C) Insight.bContacts = !Insight.bContacts;
	else if (K == EKeys::G) Insight.bFrames = !Insight.bFrames;
	else if (K == EKeys::V) ToggleFollow();
	else if (K == EKeys::M) bMeasuring = !bMeasuring, Measured.Reset();
	else if (K == EKeys::R) DrawRoute();
	else if (K == EKeys::L) PlanMission();
	else if (K == EKeys::Enter && Drawing == EDraw::Walls) EndWalls(false);
	else if (K == EKeys::Enter && !Planning.IsEmpty()) FlyPlans(false);
	else if (K == EKeys::BackSpace && Drawing == EDraw::Walls && Corners.Num()) Corners.Pop();
	else if (K == EKeys::BackSpace && PlanNow() && PlanNow()->Stops.Num()) PlanRemove(PlanNow()->Stops.Num() - 1);
	else if (K == EKeys::Enter && !Routing.IsEmpty()) EndRoute(false);
	else if (K == EKeys::P) TakePicture();
	else if (K == EKeys::B) ToGround();
	else if (K == EKeys::N) bMap = !bMap;
	else if (K == EKeys::H || K == EKeys::F1) bHelp = !bHelp;
	else if (K == EKeys::One) LookFrom(ESide::Front);
	else if (K == EKeys::Two) LookFrom(ESide::Side);
	else if (K == EKeys::Three) LookFrom(ESide::Above);
	else if (K == EKeys::Delete) Remove();
	else if (K == EKeys::SpaceBar) TogglePause();
	else if (K == EKeys::Escape && Context) Context.Reset();
	else if (K == EKeys::Escape && (bPacks || bHelp || bMenu || bPublish || bFlyTo)) bPacks = bHelp = bMenu = bPublish = bFlyTo = false;
	else if (K == EKeys::Escape && Drawing != EDraw::None) Drawing = EDraw::None, Corners.Reset(), Aim.Reset();
	else if (K == EKeys::Escape && !Planning.IsEmpty()) Planning.Reset(), PlanHeld = INDEX_NONE;
	else if (K == EKeys::Escape && !SettingsOf.IsEmpty()) CloseSettings();
	else if (K == EKeys::Escape && !Routing.IsEmpty()) Routing.Reset(), Drawn.Reset();
	else if (K == EKeys::Escape && bMeasuring) bMeasuring = false, Measured.Reset();
	else if (K == EKeys::Escape) Dialog != EDialog::None ? void(Dialog = EDialog::None) : Select(FString());
	else return false;
	return true;
}

// Vehicles that drive by themselves

void FRobosimEditor::DrawRoute()
{
	if (!Routing.IsEmpty()) return EndRoute(false);
	if (Selected.IsEmpty() || !CanDrive()) return Say(TEXT("Select a vehicle with wheels first"), true);
	bMeasuring = false, Drawing = EDraw::None, Planning.Reset();
	Routing = Selected;
	Drawn.Reset();
	Say(TEXT("Click where it shall drive. The first place again closes a round, Enter ends the way, Esc leaves it"));
}

FString FRobosimEditor::RouteWords() const
{
	FString Answer, Model = Selected;
	if (!Robots->Tell("route", TEXT("model=\"") + Model + TEXT("\""), Answer) || Answer.Contains(TEXT("route=no"))) return TEXT("stop=\"") + Model + TEXT("\"");
	const int32 End = Answer.Find(TEXT(" length="));
	return End > 0 ? Answer.Left(End) : Answer;
}

void FRobosimEditor::EndRoute(bool bLoop)
{
	const TArray<FVector> Points = Drawn;
	const FString Model = Routing;
	Routing.Reset(), Drawn.Reset();
	if (Points.Num() < (bLoop ? 3 : 1)) return;
	FString List;
	// From one place alone a way leads there from where it stands.
	if (FTransform At; Points.Num() == 1 && Pose(Model, At)) List = FString::Printf(TEXT("%.2f,%.2f "), At.GetLocation().X / 100, -At.GetLocation().Y / 100);
	for (const FVector& P : Points) List += FString::Printf(TEXT("%.2f,%.2f "), P.X / 100, -P.Y / 100);
	const FString Old = RouteWords(), After = FString::Printf(TEXT("model=\"%s\" points=\"%s\" loop=%s"), *Model, *List.TrimEnd(), bLoop ? TEXT("yes") : TEXT("no"));
	if (Tell("route", After).IsEmpty()) return;
	Told("route", Old, After, TEXT("Gave ") + Model + TEXT(" a way"));
	RouteRead = 0;
}

void FRobosimEditor::StopRoute()
{
	const FString Old = RouteWords(), After = TEXT("stop=\"") + Selected + TEXT("\"");
	if (Tell("route", After).IsEmpty()) return;
	Told("route", Old, After, TEXT("Stopped ") + Selected);
	RouteRead = 0;
}

void FRobosimEditor::ReadRoute()
{
	if (FPlatformTime::Seconds() < RouteRead + 0.5) return;
	RouteRead = FPlatformTime::Seconds();
	Route.Reset();
	if (Selected.IsEmpty() || !CanDrive()) return;
	const FString Words = RouteWords();
	FString Rest, List;
	FTransform At;
	if (!Words.Split(TEXT("points=\""), nullptr, &Rest) || !Rest.Split(TEXT("\""), &List, nullptr) || !Pose(Selected, At)) return;
	bRouteCloses = Words.Contains(TEXT("loop=yes"));
	TArray<FString> Points;
	List.ParseIntoArrayWS(Points);
	for (const FString& P : Points)
		if (FString X, Y; P.Split(TEXT(","), &X, &Y)) Route.Emplace(FCString::Atod(*X) * 100, -FCString::Atod(*Y) * 100, At.GetLocation().Z + 5);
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
	// A model that is replaced is gone for a moment; it stays selected.
	const double Time = FPlatformTime::Seconds();
	if (!Selection().ContainsByPredicate([&](const FString& Name) { return !Pose(Name, At); })) AllThere = Time;
	else if (Time > AllThere + 1)
	{
		Others.RemoveAll([&](const FString& Name) { return !Pose(Name, At); });
		if (!Pose(Selected, At)) Selected = Others.Num() ? Others.Pop() : FString();
	}
	if (FPlatformTime::Seconds() > MessageUntil) Message.Empty();
	if (!SettingsOf.IsEmpty() && Selected != SettingsOf) CloseSettings();
	if (!Routing.IsEmpty() && Selected != Routing) Routing.Reset(), Drawn.Reset();
	if (!Planning.IsEmpty() && Selected != Planning) Planning.Reset(), PlanHeld = INDEX_NONE;
	ReadRoute(), ReadSights();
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
	if (!Followed.IsEmpty() && Player && Player->GetPawn())
	{
		FTransform There;
		if (Pose(Followed, There))
		{
			Player->GetPawn()->AddActorWorldOffset(There.GetLocation() - FollowedAt);
			FollowedAt = There.GetLocation();
		}
	}
	TickTools(DeltaSeconds);
	Hands.Tick(*Robots, Selected, Held, DeltaSeconds);
	Insight.Tick(*Robots, Selected, Show.bCollisions);
	if (Script) Script->Tick(DeltaSeconds);
	if (Remote) Remote->Tick();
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

bool FRobosimEditor::Grab(const FVector2D& At)
{
	FVector Origin, Direction;
	Ray(At, Origin, Direction);
	if (!Hands.Grab(*Robots, Origin, Direction)) return false;
	if (Robots->IsPaused()) Say(TEXT("It moves when the time runs: Space"));
	return true;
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
	if (Hands.IsPulling())
	{
		FVector Origin, Direction;
		Ray(At, Origin, Direction);
		Hands.Pull(*Robots, Origin, Direction);
		return;
	}
	if (Drawing == EDraw::Walls)
	{
		// All corners stand as high as the first.
		FVector Origin, Direction, Point;
		Ray(At, Origin, Direction);
		if (Corners.IsEmpty()) PointUnder(At, Point), Aim = Point;
		else if (Direction.Z < -1e-3) Aim = Straight(Origin + Direction * ((Corners[0].Z - Origin.Z) / Direction.Z));
		return;
	}
	if (const FPlan* Plan = PlanNow())
	{
		Hover = EHandle::None;
		FVector Origin, Direction;
		Ray(At, Origin, Direction);
		if (Plan->Stops.IsValidIndex(PlanHeld) && FMath::Abs(Direction.Z) > 1e-3)
			if (const double Far = (Plan->Stops[PlanHeld].At.Z - Origin.Z) / Direction.Z; Far > 0 && Far < 500000) PlanMove(Origin + Direction * Far);
		return;
	}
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
	Robots->Do([Poses = Carried()](const FRobosimApi& Api, rs_world* W)
	{
		for (const auto& [Name, Where] : Poses)
		{
			char Error[512] = "";
			const rs_pose P = RobosimFrames::Pose(Where);
			if (Api.rs_set_pose(W, IdOf(Api, W, Name), &P, Error, sizeof Error)) return Text(Error);
		}
		return FString();
	}, [Weak = AsWeak(), At, Size, bSnap](const FString& Error)
	{
		const TSharedPtr<FRobosimEditor> Self = Weak.Pin();
		if (!Self) return;
		Self->bPoseUnderWay = false;
		if (!Error.IsEmpty()) Self->Say(Error, true);
		else if (Self->bPoseWaiting && Self->Grabbed != EHandle::None) Self->SetPoses(Self->Carried());
		Self->bPoseWaiting = false;
	});
}

// Where all that is in the hand has to be.
FRobosimEditor::FPoses FRobosimEditor::Carried() const
{
	FPoses All = AllBefore;
	for (auto& [Name, At] : All) At = Name == Selected ? Now : At.GetRelativeTransform(Before) * Now;
	return All;
}

bool FRobosimEditor::Pressed(const FVector2D& At, const FVector2D& Size, bool bToggle)
{
	if (!Routing.IsEmpty())
	{
		FVector Point;
		FVector2D First;
		// The first place again closes the way.
		if (Drawn.Num() > 2 && Project(Drawn[0], First) && FVector2D::Distance(First * Size, At * Size) < 14) EndRoute(true);
		else if (PointUnder(At, Point)) Drawn.Add(Point);
		return false;
	}
	Context.Reset();
	const auto ToScreen = [&](const FVector& Point, FVector2D& Out)
	{
		if (!Project(Point, Out)) return false;
		Out *= Size;
		return true;
	};
	if (Drawing == EDraw::Walls)
	{
		Moved(At, Size, false);
		FVector2D First;
		if (Aim) DrawAt(*Aim, Corners.Num() > 2 && ToScreen(Corners[0], First) && FVector2D::Distance(First, At * Size) < 14);
		return false;
	}
	if (Drawing != EDraw::None)
	{
		FVector Origin, Direction;
		Ray(At, Origin, Direction);
		ARobosimWorld::FHit Hit;
		if (!Robots->Raycast(Origin, Direction, Hit) || Hit.bGround) Say(TEXT("Click on a wall that was drawn here"), true);
		else Select(Hit.Model), Cut(Hit.Point);
		return false;
	}
	if (PlanNow())
	{
		if (FVector Point; PointUnder(At, Point)) PlanPress(ToScreen, At * Size, Point);
		return false;
	}
	if (bFlyTo)
	{
		if (FVector Point; PointUnder(At, Point)) FlyTo(Point);
		return false;
	}
	if (bMeasuring)
	{
		FVector Point;
		if (Measured.Num() >= 2) Measured.Reset();
		if (PointUnder(At, Point)) Measured.Add(Point);
		if (Measured.Num() == 2)
		{
			const FVector Way = (Measured[1] - Measured[0]) / 100;
			Say(FString::Printf(TEXT("%.3f m: %.3f east, %.3f north, %.3f up"), Way.Size(), Way.X, 0 - Way.Y, Way.Z));
		}
		return false;
	}
	Grabbed = HandleAt(At, Size);
	if (Grabbed != EHandle::None && Pose(Selected, Before) && OnHandle(At, GrabPoint))
	{
		Now = Before;
		AllBefore = Together(Before, Before);
		// Time stands still in the hand; otherwise the physics would pull as well.
		bResume = !Robots->IsPaused();
		if (bResume) Edit([](const FRobosimApi& Api, rs_world* W) { Api.rs_set_paused(W, 1); return FString(); });
		return true;
	}
	Grabbed = EHandle::None;
	FVector Origin, Direction;
	Ray(At, Origin, Direction);
	ARobosimWorld::FHit Hit;
	Select(Robots->Raycast(Origin, Direction, Hit) && !Hit.bGround ? Hit.Model : FString(), bToggle);
	return false;
}

void FRobosimEditor::Released()
{
	if (Robots.IsValid()) Hands.LetGo(*Robots);
	PlanHeld = INDEX_NONE;
	if (Grabbed == EHandle::None) return;
	Grabbed = EHandle::None;
	if (!Now.Equals(Before, 1e-3))
	{
		const FPoses New = Carried();
		SetPoses(New);
		Did(Named(Mode == EMode::Move ? TEXT("Moved") : TEXT("Turned"), New), [this, Old = AllBefore] { SetPoses(Old); }, [this, New] { SetPoses(New); });
	}
	if (bResume) Edit([](const FRobosimApi& Api, rs_world* W) { Api.rs_set_paused(W, 0); return FString(); });
	bResume = false;
}

// The camera

void FRobosimEditor::OpenContext(const FVector2D& At)
{
	FVector Origin, Direction;
	Ray(At, Origin, Direction);
	ARobosimWorld::FHit Hit;
	ContextOf = Robots->Raycast(Origin, Direction, Hit) && !Hit.bGround ? Hit.Model : FString();
	if (!ContextOf.IsEmpty() && !IsSelected(ContextOf)) Select(ContextOf);
	PointUnder(At, ContextPoint);
	Context = At;
}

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

void FRobosimEditor::ToggleFollow()
{
	FTransform At;
	if (!Followed.IsEmpty() && (Selected == Followed || Selected.IsEmpty()))
	{
		Say(TEXT("The camera stays"));
		Followed.Reset();
	}
	else if (!Pose(Selected, At)) Say(TEXT("Select what the camera shall follow"));
	else
	{
		Followed = Selected, FollowedAt = At.GetLocation();
		Say(TEXT("The camera goes along with ") + Followed);
	}
}

void FRobosimEditor::GoWith(const FString& Model)
{
	FTransform At;
	Followed = !Model.IsEmpty() && Pose(Model, At) ? Model : FString();
	FollowedAt = At.GetLocation();
}

void FRobosimEditor::LookFrom(ESide Side)
{
	FBox Box(ForceInit);
	FTransform At;
	TArray<FString> Names = Selection();
	const bool bAll = Names.IsEmpty();
	if (bAll) Names = Robots->ModelNames();
	for (const FString& Name : Names)
	{
		const FBox Own = Robots->ModelBox(Name);
		// The ground has no end; it does not count.
		if (Own.IsValid && Pose(Name, At) && (!bAll || Own.GetSize().GetMax() < 20000)) Box += Own.TransformBy(At);
	}
	if (!Box.IsValid) return;
	const FVector Way = Side == ESide::Above ? FVector(0, 0, -1) : Side == ESide::Front ? FVector(-1, 0, 0) : FVector(0, 1, 0);
	APlayerController* Player = Robots->GetWorld()->GetFirstPlayerController();
	// From above, north is up in the picture.
	Player->SetControlRotation(Side == ESide::Above ? FRotator(-89, -90, 0) : Way.Rotation());
	Player->GetPawn()->SetActorLocation(Box.GetCenter() - Way * FMath::Max(Box.GetExtent().Size() * 3.5, 100.0));
}

void FRobosimEditor::TakePicture()
{
	FString Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("ROBOSIM_PICTURES"));
	if (Folder.IsEmpty()) Folder = FPlatformMisc::GetEnvironmentVariable(TEXT("HOME")) / TEXT("robosim/pictures");
	const FString File = Folder / FDateTime::Now().ToString(TEXT("%Y-%m-%d_%H-%M-%S")) + TEXT(".png");
	FScreenshotRequest::RequestScreenshot(File, false, false);
	Say(TEXT("Picture: ") + File);
}

void FRobosimEditor::NextPace()
{
	static const double Paces[] = {0, 2, 5, -1, 0.1, 0.5};
	int32 I = 0;
	while (I < 5 && Paces[I] != Pace) ++I;
	Pace = Paces[(I + 1) % 6];
	if (Robots.IsValid()) Robots->SetPace(Pace);
}
