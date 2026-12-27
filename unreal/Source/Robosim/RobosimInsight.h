#pragma once

#include "CoreMinimal.h"
#include "robosim/core.h"

class ARobosimWorld;

/** What nobody sees of a running world: where bodies touch, and the frames and masses of the selected model. */
class FRobosimInsight
{
public:
	/** Call every frame. */
	void Tick(ARobosimWorld& World, const FString& Selected, bool bShapes = false);
	void Forget() { bAsked = false; Touching.Reset(), Skeleton.Reset(); }

	bool bContacts = false, bFrames = false;
	const TArray<rs_contact>& Contacts() const { return Touching; }
	const TArray<rs_frame>& Frames() const { return Skeleton; }

private:
	bool bAsked = false;
	TArray<rs_contact> Touching;
	TArray<rs_frame> Skeleton;
};
