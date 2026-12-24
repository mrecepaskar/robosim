#pragma once

#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "RobosimCore.h"

class ARobosimWorld;

/** What a person does to the running world in the editor: drives the selected robot with the arrow keys,
 *  moves its joints, and pulls at things with the mouse. */
class FRobosimHands
{
public:
	/** `Keys` are held down now; none count while the person types. */
	void Tick(ARobosimWorld& World, const FString& Selected, const TSet<FKey>& Keys, float DeltaSeconds);
	void Forget(); // another world opens

	/** Whether a key steers the selected robot. */
	bool Steers(const FKey& Key) const;
	int32 Kind() const { return Drives; }
	double Speed = 1; // m/s

	const TArray<rs_joint>& Joints() const { return All; }
	void Hold(ARobosimWorld& World, rs_id Joint, double Value);
	void Free(ARobosimWorld& World); // all joints of the selected model

	/** Takes hold of what a ray meets. */
	bool Grab(ARobosimWorld& World, const FVector& Origin, const FVector& Direction);
	/** Pulls it to where the ray points, as far away as it was. */
	void Pull(ARobosimWorld& World, const FVector& Origin, const FVector& Direction);
	void LetGo(ARobosimWorld& World);
	bool IsPulling() const { return Visual != 0; }
	/** From where it is held to where it is pulled. */
	TArray<FVector> Rope(const ARobosimWorld& World) const;

private:
	void Send(ARobosimWorld& World);

	rs_id Model = 0;
	int32 Drives = RS_DRIVE_NONE;
	TArray<rs_joint> All;
	double Linear[3] = {}, Angular[3] = {}; // sent last
	double SinceSent = 0, SinceRead = 1;
	int32 Zeros = 0; // still to send, so that it surely stops

	rs_id Visual = 0;
	FVector Grip, Start, Target, Normal; // Grip in the frame of the visual
};
