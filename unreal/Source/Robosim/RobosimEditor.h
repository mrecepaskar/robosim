#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "RobosimViews.h"
#include "RobosimWorld.h"

class FRobosimScript;
class SRobosimEditor;

/**
 * The world editor: selection, handles, undo, library and files. The widgets in
 * RobosimEditorUi.cpp only show this state and pass input on. Models are known by
 * name here, because an undone removal brings a model back under a new id.
 */
class FRobosimEditor : public TSharedFromThis<FRobosimEditor>
{
public:
	static TSharedPtr<FRobosimEditor> Create(ARobosimWorld& Robots);
	~FRobosimEditor();
	void Tick(float DeltaSeconds);

	enum class EMode { Move, Turn };
	enum class EHandle { None, X, Y, Z, Ground };
	enum class EDialog { None, Open, Save };

	// Library
	struct FAsset { FString Name, Group, Source; };
	const TArray<TSharedPtr<FAsset>>& Library() const { return Assets; }
	TArray<FString> Worlds() const;

	// State
	ARobosimWorld* World() const { return Robots.Get(); }
	FString Selected;
	EMode Mode = EMode::Move;
	EHandle Hover = EHandle::None, Grabbed = EHandle::None;
	EDialog Dialog = EDialog::None;
	FString Message;
	bool bError = false;
	/** The left panel shows the topics in the place of the library. */
	bool bTopics = false;
	FRobosimViews& Views() const { return *Topics; }
	void ToggleView(const FString& Topic);
	bool HasChanges() const { return State() != SavedState; }
	bool CanUndo() const { return Done.Num() > 0; }
	bool CanRedo() const { return Undone.Num() > 0; }
	bool Pose(const FString& Name, FTransform& Out) const;
	FString SavePath() const;

	// Commands
	void Add(const FAsset& Asset, const FVector& Point);
	void AddInView(const FAsset& Asset);
	void Remove();
	void Duplicate();
	void MoveTo(const FTransform& To); // the selected model, with undo
	void Undo();
	void Redo();
	void TogglePause();
	void StepOnce();
	void Focus();
	void Save(const FString& Path);
	void SaveOrAsk();
	void Open(const FString& Path);
	void Say(const FString& Text, bool bIsError = false);
	/** Keyboard shortcuts; false when the key means nothing here. */
	bool Key(const FKey& Key, bool bCtrl, bool bShift);

	// The picture. Points on it are fractions of its size, 0,0 at the top left.
	bool Project(const FVector& Point, FVector2D& Out) const;
	void Ray(const FVector2D& At, FVector& Origin, FVector& Direction) const;
	bool PointUnder(const FVector2D& At, FVector& Out) const; // where a dropped model lands
	/** The corners of a handle on the screen, and its end point. */
	TArray<FVector> HandleLine(EHandle Handle) const;
	static FVector Axis(EHandle Handle);

	// Mouse. Aspect turns fractions into pixels.
	void Moved(const FVector2D& At, const FVector2D& Size, bool bSnap);
	bool Pressed(const FVector2D& At, const FVector2D& Size);
	void Released();
	bool bLooking = false;
	void Look(const FVector2D& Pixels);
	void Pan(const FVector2D& Pixels);
	void Dolly(double Steps);
	TSet<FKey> Held;

	TOptional<FVector> DropPoint; // shown while a model is dragged in

private:
	friend class FRobosimScript;
	struct FChange { FString Label; TFunction<void()> Undo, Redo; int32 Id = 0; };
	void Did(const FString& Label, TFunction<void()> Undo, TFunction<void()> Redo);
	int32 State() const { return Done.Num() ? Done.Last().Id : 0; }
	void Edit(ARobosimWorld::FEdit What, TFunction<void()> Then = nullptr); // says so when it fails
	void Spawn(const FString& Source, const FString& Name, const FTransform& At, TFunction<void(const FString& Name)> Then = nullptr);
	void RemoveModel(const FString& Name);
	void SetPose(const FString& Name, const FTransform& To);
	double HandleSize() const;
	EHandle HandleAt(const FVector2D& At, const FVector2D& Size) const;
	bool OnHandle(const FVector2D& At, FVector& Out) const; // the mouse on the grabbed axis or plane
	void FindAssets();

	TWeakObjectPtr<ARobosimWorld> Robots;
	TSharedPtr<SRobosimEditor> Widget;
	TUniquePtr<FRobosimScript> Script;
	TUniquePtr<FRobosimViews> Topics;
	TArray<TSharedPtr<FAsset>> Assets;
	TArray<FChange> Done, Undone;
	int32 SavedState = 0, LastId = 0;
	FString SavedPath;
	double MessageUntil = 0;

	FMatrix ViewProjection = FMatrix::Identity, Inverse = FMatrix::Identity;
	FVector Eye = FVector::ZeroVector;
	double Speed = 600; // cm/s

	// While a handle is dragged
	FTransform Before, Now;
	FVector GrabPoint = FVector::ZeroVector;
	bool bResume = false, bPoseUnderWay = false, bPoseWaiting = false;
};
