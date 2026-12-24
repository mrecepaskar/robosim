#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"

class FRobosimEditor;
class SWidget;

/**
 * Plays a file of user input through Slate, as if a person sat there, and checks
 * the result. For tests without a screen: -RobosimScript=FILE. One command a line:
 *
 *   wait SECONDS                 click TEXT               click @TAG
 *   model NAME                   (clicks on it)           ground X Y  (clicks on the ground, metres)
 *   drag X|Y|Z|G RIGHT DOWN      (a handle, by pixels)    drop ASSET X Y  (library to the ground)
 *   rightdrag RIGHT DOWN         wheel STEPS              key [ctrl+][shift+]NAME
 *   type TEXT                    shot FILE.png            look X Y Z  AT_X AT_Y AT_Z
 *   open PATH                    (a world, or a robot into this one)
 *   hold KEY SECONDS             pull NAME RIGHT DOWN SECONDS  (Shift and the mouse, by pixels)
 *   expect joint NAME VALUE TOL  (of the selected model)
 *   expect pose NAME X Y Z TOL   expect yaw NAME DEG TOL  expect selected [NAME]
 *   expect model NAME            expect gone NAME         expect paused|running
 *   expect file PATH             expect world NAME
 *
 * An `expect` waits up to 5 s for its condition. Ends with "Script: PASS" or
 * "Script: FAIL" in the log, and closes the program.
 */
class FRobosimScript
{
public:
	FRobosimScript(FRobosimEditor& InEditor, const FString& File);
	void Tick(float DeltaSeconds);

private:
	bool Run(const FString& Line); // false: try again in the next frame
	bool Expect(const TArray<FString>& Words);
	void Queue(TFunction<void()> Step) { Steps.Add(MoveTemp(Step)); }
	void MouseTo(const FVector2D& Screen);
	void Button(const FKey& Key, bool bDown);
	void ClickAt(const FVector2D& Screen);
	void DragPath(const FVector2D& From, const FVector2D& To, const FKey& Key);
	bool ToScreen(const FVector& Point, FVector2D& Out) const;
	TSharedPtr<SWidget> Find(const FString& What) const;
	void Fail(const FString& Why);

	FRobosimEditor& Editor;
	TArray<FString> Lines;
	int32 Next = 0, Checks = 0, Failures = 0;
	double Rest = 0; // before the next of the Steps
	double Wait = 0, Patience = 0;
	TArray<TFunction<void()>> Steps; // one for each frame
	FVector2D Mouse = FVector2D::ZeroVector;
	TSet<FKey> Down;
	bool bCtrlHeld = false, bShiftHeld = false;
	bool bOver = false;
};
