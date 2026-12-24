#include "RobosimHands.h"

#include "RobosimWorld.h"

namespace
{
	rs_world* Of(const ARobosimWorld& World) { return World.GetRunner() ? World.GetRunner()->World() : nullptr; }
	void Out(const FVector& P, double* To) { To[0] = P.X / 100, To[1] = -P.Y / 100, To[2] = P.Z / 100; }
}

void FRobosimHands::Forget()
{
	Model = Visual = 0, Drives = RS_DRIVE_NONE, Zeros = 0;
	All.Reset();
	for (int32 K = 0; K < 3; ++K) Linear[K] = Angular[K] = 0;
}

bool FRobosimHands::Steers(const FKey& K) const
{
	if (Drives == RS_DRIVE_NONE) return false;
	return K == EKeys::Up || K == EKeys::Down || K == EKeys::Left || K == EKeys::Right || (Drives == RS_DRIVE_AIR && (K == EKeys::PageUp || K == EKeys::PageDown));
}

void FRobosimHands::Send(ARobosimWorld& World)
{
	char Error[256];
	if (rs_world* W = Of(World)) World.GetApi().rs_drive(W, Model, Linear, Angular, Error, sizeof Error);
	SinceSent = 0;
}

void FRobosimHands::Tick(ARobosimWorld& World, const FString& Selected, const TSet<FKey>& Keys, float DeltaSeconds)
{
	rs_world* W = Of(World);
	if (!W) return;
	const FRobosimApi& Api = World.GetApi();
	const rs_id Now = World.IdOfModel(Selected);
	SinceRead += DeltaSeconds;
	if (Now != Model)
	{
		if (Zeros)
		{
			for (int32 K = 0; K < 3; ++K) Linear[K] = Angular[K] = 0;
			Send(World); // nobody holds the wheel any more
		}
		Zeros = 0;
		Model = Now;
		SinceRead = 1;
	}
	if (SinceRead > 0.05)
	{
		SinceRead = 0;
		Drives = Model ? Api.rs_drives(W, Model) : RS_DRIVE_NONE;
		All.SetNumZeroed(int32(Api.rs_joints(W, Model, nullptr, 0)));
		All.SetNum(FMath::Min(All.Num(), int32(Api.rs_joints(W, Model, All.GetData(), All.Num()))));
	}
	if (Drives == RS_DRIVE_NONE) return;
	auto Axis = [&](const FKey& More, const FKey& Less) { return double(Keys.Contains(More)) - double(Keys.Contains(Less)); };
	const bool bSideways = Drives == RS_DRIVE_AIR && (Keys.Contains(EKeys::LeftShift) || Keys.Contains(EKeys::RightShift));
	const double Side = Axis(EKeys::Left, EKeys::Right);
	const double Turn = FMath::Clamp(Speed, 0.5, 1.5);
	const double Wanted[4] = {Axis(EKeys::Up, EKeys::Down) * Speed, bSideways ? Side * Speed : 0,
		Drives == RS_DRIVE_AIR ? Axis(EKeys::PageUp, EKeys::PageDown) * Speed : 0, bSideways ? 0 : Side * Turn};
	double* const Sent[4] = {&Linear[0], &Linear[1], &Linear[2], &Angular[2]};
	bool bMoves = false;
	for (int32 K = 0; K < 4; ++K)
	{
		// From standing to full speed in a third of a second.
		*Sent[K] = FMath::FInterpConstantTo(*Sent[K], Wanted[K], DeltaSeconds, 3 * FMath::Max(K == 3 ? Turn : Speed, 0.1));
		bMoves |= *Sent[K] != 0 || Wanted[K] != 0;
	}
	if (bMoves) Zeros = 5;
	if (!Zeros || (SinceSent += DeltaSeconds) < 0.04) return;
	if (!bMoves) --Zeros;
	Send(World);
}

void FRobosimHands::Hold(ARobosimWorld& World, rs_id Joint, double Value)
{
	char Error[256];
	if (rs_world* W = Of(World)) World.GetApi().rs_move_joint(W, Joint, RS_JOINT_HOLD, Value, Error, sizeof Error);
	for (rs_joint& J : All)
		if (J.id == Joint) J.held = 1, J.target = Value;
}

void FRobosimHands::Free(ARobosimWorld& World)
{
	char Error[256];
	if (rs_world* W = Of(World))
		for (const rs_joint& J : All) World.GetApi().rs_move_joint(W, J.id, RS_JOINT_FREE, 0, Error, sizeof Error);
}

bool FRobosimHands::Grab(ARobosimWorld& World, const FVector& Origin, const FVector& Direction)
{
	ARobosimWorld::FHit Hit;
	if (!World.Raycast(Origin, Direction, Hit) || Hit.bGround) return false;
	const FTransform* Pose = World.PoseOfId(Hit.Visual);
	if (!Pose) return false;
	Visual = Hit.Visual;
	Grip = Pose->InverseTransformPosition(Hit.Point);
	Start = Target = Hit.Point;
	Normal = Direction;
	Pull(World, Origin, Direction);
	return true;
}

void FRobosimHands::Pull(ARobosimWorld& World, const FVector& Origin, const FVector& Direction)
{
	rs_world* W = Of(World);
	const double Slope = Direction | Normal;
	if (!W || !Visual || Slope < 0.05) return;
	Target = Origin + Direction * (((Start - Origin) | Normal) / Slope);
	double From[3], To[3];
	Out(Start, From), Out(Target, To);
	World.GetApi().rs_pull(W, Visual, From, To);
}

void FRobosimHands::LetGo(ARobosimWorld& World)
{
	if (rs_world* W = Visual ? Of(World) : nullptr) World.GetApi().rs_let_go(W);
	Visual = 0;
}

TArray<FVector> FRobosimHands::Rope(const ARobosimWorld& World) const
{
	const FTransform* Pose = Visual ? World.PoseOfId(Visual) : nullptr;
	return Pose ? TArray<FVector>{Pose->TransformPosition(Grip), Target} : TArray<FVector>();
}
