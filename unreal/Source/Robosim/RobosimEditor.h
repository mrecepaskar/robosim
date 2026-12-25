#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "RobosimViews.h"
#include "RobosimHands.h"
#include "RobosimInsight.h"
#include "RobosimWorld.h"

class FRobosimRemote;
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
	FString Selected; // the handles stand at this one
	TArray<FString> Others; // selected as well
	TArray<FString> Selection() const; // all of them
	bool IsSelected(const FString& Name) const { return Selected == Name || Others.Contains(Name); }
	void Select(const FString& Name, bool bToggle = false); // toggling keeps the rest
	EMode Mode = EMode::Move;
	EHandle Hover = EHandle::None, Grabbed = EHandle::None;
	EDialog Dialog = EDialog::None;
	FString Message;
	bool bError = false;
	/** The left panel shows the topics in the place of the library. */
	bool bTopics = false;
	FRobosimViews& Views() const { return *Topics; }
	void ToggleView(const FString& Topic);
	/** The corners of what the camera of an open view sees, some metres before it, after the place of the camera itself; or nothing. */
	TArray<FVector> Sight(const FRobosimViews::FView& View) const;
	/** Which camera sends this topic, or nothing. */
	FString CameraOf(const FString& Topic) const;
	/** Starts or ends a film of what the camera of a view sees, in ~/robosim/videos. */
	void ToggleRecording(FRobosimViews::FView& View);
	/** Tells where players find the camera, and starts the server when there is none. */
	void ShowAddress(const FRobosimViews::FView& View);
	bool bSound = true;
	void ToggleSound();
	void SaveCurves(const FString& Topic);
	/** Starts or ends keeping what the cameras see for training, in ~/robosim/datasets. */
	void ToggleCollect();
	/** Pictures kept so far; negative when none are being kept. */
	int64 Collected() const;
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
	void MoveTo(const FTransform& To); // the selected model and the others with it, with undo
	/** Size, colour and lamps of the selected models. They are made anew, so joints start over. */
	void Change(const rs_change& What, const FString& Label);
	bool HasLamps() const; // among the selected
	/** What can be set in the first selected model, for a panel; changes are made together. */
	struct FSetting { FString Path, Group, Name, Value, About, New; bool Changed() const { return New != Value; } };
	TArray<TSharedPtr<FSetting>> Settings;
	FString SettingsOf; // the panel is open while this names a model
	void OpenSettings(const FString& Name = FString()); // or of this model
	void ApplySettings();
	void CloseSettings() { SettingsOf.Reset(), Settings.Reset(); }
	/** Where the sun stands, in degrees: its height and its direction from x to y. */
	bool SunAngles(double& Height, double& Direction) const;
	void TurnSun(double Height, double Direction); // without undo, for every small move of a slider
	rs_weather GetWeather() const { return Robots.IsValid() ? Robots->GetWeather() : rs_weather{}; }
	void ChangeWeather(const rs_weather& To); // without undo
	void WeatherChanged(const rs_weather& From, const rs_weather& To); // remembers the whole move
	rs_wind GetWind() const { return Robots.IsValid() ? Robots->GetWind() : rs_wind{}; }
	void ChangeWind(const rs_wind& To); // without undo
	void WindChanged(const rs_wind& From, const rs_wind& To); // remembers the whole move
	void Gust(double Strength, double Duration); // one, now
	/** A named state of the sky, "partly_cloudy"; the core knows them. With undo. */
	void SetSky(const FString& Name);
	TArray<FString> Skies(FString* Which = nullptr) const;
	/** Settings as words, see rs_tell; says what is wrong. */
	FString Tell(const char* What, const FString& Words = FString());
	void Told(const char* What, const FString& From, const FString& To, const FString& Label); // remembers a change made by Tell
	static TArray<FString> WindRecords(); // names of measured winds, as rs_wind takes them
	void SunTurned(double FromHeight, double FromDirection, double Height, double Direction); // remembers the whole move
	void Undo();
	void Redo();
	void TogglePause();
	void StepOnce();
	void Focus();
	/** The model that the camera goes along with; empty: none. */
	FString Followed;
	void GoWith(const FString& Model); // or with nobody
	void ToggleFollow();
	/** Looks at the selection, or at the whole world, from above, the front or the side. */
	enum class ESide { Above, Front, Side };
	void LookFrom(ESide Side);
	/** Keeps the picture, without the panels, in ~/robosim/pictures. */
	void TakePicture();
	/** While it measures, clicks set the two ends of a line. */
	bool bMeasuring = false;
	TArray<FVector> Measured;
	/** While the way of a vehicle is drawn: its name, and the places clicked so far. */
	FString Routing;
	TArray<FVector> Drawn;
	/** The way of the selected vehicle, read twice a second. */
	TArray<FVector> Route;
	bool bRouteCloses = false;
	bool CanDrive() const { return Hands.Kind() == RS_DRIVE_GROUND; }
	void DrawRoute(); // begins, or ends with what is drawn
	void EndRoute(bool bLoop);
	void StopRoute();
	/** How fast the time goes: 0 as the world asks for, below 0 as fast as it can. */
	double Pace = 0;
	void NextPace();
	void Save(const FString& Path);
	void SaveOrAsk();
	void Open(const FString& Path);
	void Say(const FString& Text, bool bIsError = false);
	/** Keyboard shortcuts; false when the key means nothing here. */
	bool Key(const FKey& Key, bool bCtrl, bool bShift);

	// The picture. Points on it are fractions of its size, 0,0 at the top left.
	bool Project(const FVector& Point, FVector2D& Out) const;
	bool PointUnder(const FVector2D& At, FVector& Out) const; // where a dropped model lands
	/** The corners of a handle on the screen, and its end point. */
	TArray<FVector> HandleLine(EHandle Handle) const;
	static FVector Axis(EHandle Handle);

	// Mouse. Aspect turns fractions into pixels.
	void Moved(const FVector2D& At, const FVector2D& Size, bool bSnap);
	bool Pressed(const FVector2D& At, const FVector2D& Size, bool bToggle = false);
	void Released();
	bool bLooking = false;
	void Look(const FVector2D& Pixels);
	void Pan(const FVector2D& Pixels);
	void Dolly(double Steps);
	TSet<FKey> Held;

	/** Driving, joints and pulling, while the world runs. */
	FRobosimHands Hands;
	FString RouteWords() const; // what brings the way of the selected vehicle back
	void ReadRoute();
	double RouteRead = 0;
	FRobosimInsight Insight;
	void Ray(const FVector2D& At, FVector& Origin, FVector& Direction) const;
	bool Grab(const FVector2D& At);

	const FVector& EyePlace() const { return Eye; }

	TOptional<FVector> DropPoint; // shown while a model is dragged in

private:
	/** What can be set while the model runs: its cameras, the faults of its sensors, its battery and its sound. */
	void AddLiveSettings(const FString& Model);
	void ReadSights();
	void TellAll(const TArray<TPair<FString, FString>>& Words);
	friend class FRobosimScript;
	struct FChange { FString Label; TFunction<void()> Undo, Redo; int32 Id = 0; };
	void Did(const FString& Label, TFunction<void()> Undo, TFunction<void()> Redo);
	int32 State() const { return Done.Num() ? Done.Last().Id : 0; }
	void Edit(ARobosimWorld::FEdit What, TFunction<void()> Then = nullptr); // says so when it fails
	/** Models with all that is needed to bring them back. */
	struct FKept { FString Name, Sdf; FTransform At; };
	using FKeptList = TSharedRef<TArray<FKept>, ESPMode::ThreadSafe>;
	FKeptList Keep() const; // the selected ones, the texts still empty
	/** Gives every selected model, or only the first, the text that `How` makes of its own; an error in its char array ends all. */
	using FRewrite = TFunction<TArray<char>(const FRobosimApi& Api, const char* Sdf, char (&Error)[512])>;
	void Rewrite(FKeptList Old, FRewrite How, const FString& Label, TFunction<void()> Then = nullptr);
	static FString ReadTexts(const FRobosimApi& Api, rs_world* W, TArray<FKept>& Models);
	void Spawn(FKeptList Models, TFunction<void()> Then = nullptr); // fills in the names they get
	void Remove(FKeptList Models);
	void Replace(FKeptList Models); // by the same with other texts, where they are now
	using FPoses = TArray<TPair<FString, FTransform>>;
	FPoses Together(const FTransform& From, const FTransform& To) const; // the selection when its first model moves so
	void SetPoses(const FPoses& To);
	FPoses Carried() const;
	void SetSun(double Height, double Direction);
	void SetWeather(const rs_weather& To);
	void SetWind(const rs_wind& To);
	double HandleSize() const;
	EHandle HandleAt(const FVector2D& At, const FVector2D& Size) const;
	bool OnHandle(const FVector2D& At, FVector& Out) const; // the mouse on the grabbed axis or plane
	void FindAssets();

	TWeakObjectPtr<ARobosimWorld> Robots;
	FString CollectFolder; // empty: not collecting
	TSharedPtr<SRobosimEditor> Widget;
	TUniquePtr<FRobosimScript> Script;
	TUniquePtr<FRobosimRemote> Remote;
	TUniquePtr<FRobosimViews> Topics;
	TArray<TSharedPtr<FAsset>> Assets;
	TArray<FChange> Done, Undone;
	int32 SavedState = 0, LastId = 0;
	FString SavedPath;
	double MessageUntil = 0, AllThere = 0;

	FMatrix ViewProjection = FMatrix::Identity, Inverse = FMatrix::Identity;
	FVector Eye = FVector::ZeroVector;
	double Speed = 600; // cm/s

	// While a handle is dragged
	FTransform Before, Now;
	FPoses AllBefore;
	FVector FollowedAt = FVector::ZeroVector;
	bool bSunUnderWay = false, bWeatherUnderWay = false, bWindUnderWay = false;
	FVector GrabPoint = FVector::ZeroVector;
	bool bResume = false, bPoseUnderWay = false, bPoseWaiting = false;
};
