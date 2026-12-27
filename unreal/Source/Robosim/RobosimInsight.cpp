#include "RobosimInsight.h"

#include "RobosimWorld.h"

void FRobosimInsight::Tick(ARobosimWorld& World, const FString& Selected, bool bShapes)
{
	rs_world* W = World.GetRunner() ? World.GetRunner()->World() : nullptr;
	if (!W) return;
	const FRobosimApi& Api = World.GetApi();
	if (bAsked != bContacts) Api.rs_watch_contacts(W, bAsked = bContacts);
	Touching.Reset(), Skeleton.Reset();
	if (bContacts)
	{
		// There may be some more of them by the second call.
		Touching.SetNumZeroed(int32(Api.rs_contacts(W, nullptr, 0)) + 16);
		Touching.SetNum(FMath::Min(Touching.Num(), int32(Api.rs_contacts(W, Touching.GetData(), Touching.Num()))));
	}
	if (const rs_id Model = bFrames || bShapes ? World.IdOfModel(Selected) : 0)
	{
		Skeleton.SetNumZeroed(int32(Api.rs_frames(W, Model, nullptr, 0)) + 16);
		Skeleton.SetNum(FMath::Min(Skeleton.Num(), int32(Api.rs_frames(W, Model, Skeleton.GetData(), Skeleton.Num()))));
	}
}
