#include "RobosimCore.h"

#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "HAL/RunnableThread.h"

#include <dlfcn.h>
#include <signal.h>

DEFINE_LOG_CATEGORY(LogRobosim);

#if NO_LOGGING
void RobosimPrint(const TCHAR* Verbosity, const FString& Line)
{
	printf("LogRobosim: %s: %s\n", TCHAR_TO_UTF8(Verbosity), TCHAR_TO_UTF8(*Line));
	fflush(stdout);
}
#endif

bool FRobosimApi::Load(const FString& Path, FString& Error)
{
	// Unreal and the robotics stack bring their own copies of common libraries
	// and of operator new. A separate link namespace keeps them fully apart,
	// including the plugins that the core loads later.
	void* Handle = dlmopen(LM_ID_NEWLM, TCHAR_TO_UTF8(*Path), RTLD_NOW | RTLD_LOCAL);
	if (!Handle)
	{
		Error = UTF8_TO_TCHAR(dlerror());
		return false;
	}
#define X(Name) \
	Name = reinterpret_cast<decltype(Name)>(dlsym(Handle, #Name)); \
	if (!Name) { Error = TEXT("missing function " #Name); return false; }
	ROBOSIM_FUNCTIONS(X)
#undef X
	if (rs_abi_version() != RS_ABI_VERSION)
	{
		Error = FString::Printf(TEXT("core has interface version %u, expected %u"),
			rs_abi_version(), RS_ABI_VERSION);
		return false;
	}
	return true;
}

FRobosimRunner::FRobosimRunner(const FRobosimApi& InApi, FString InWorldFile, FString InConfigFile)
	: Api(InApi), WorldFile(MoveTemp(InWorldFile)), ConfigFile(MoveTemp(InConfigFile))
{
	Thread = FRunnableThread::Create(this, TEXT("RobosimPhysics"), 8 * 1024 * 1024, TPri_AboveNormal);
}

FRobosimRunner::~FRobosimRunner()
{
	if (Thread)
	{
		Thread->Kill(true);
		delete Thread;
	}
	// Closed here, not in Run, so that a query can never meet a closed world.
	if (rs_world* W = Opened.exchange(nullptr)) Api.rs_close(W);
}

uint32 FRobosimRunner::Run()
{
	// The engine behind the core installs signal handlers; Unreal's must survive.
	struct sigaction OldInt, OldTerm;
	sigaction(SIGINT, nullptr, &OldInt);
	sigaction(SIGTERM, nullptr, &OldTerm);
	const FTCHARToUTF8 WorldUtf8(*WorldFile), ConfigUtf8(*ConfigFile);
	// -RobosimRecord=FOLDER records the run; such a folder opens like a world and plays.
	FString Record;
	FParse::Value(FCommandLine::Get(), TEXT("RobosimRecord="), Record);
	const FTCHARToUTF8 RecordUtf8(*Record);
	char Err[512] = "";
	rs_config Config = {RS_ABI_VERSION, WorldUtf8.Get(), ConfigFile.IsEmpty() ? nullptr : ConfigUtf8.Get(), Record.IsEmpty() ? nullptr : RecordUtf8.Get()};
	rs_world* W = Api.rs_open(&Config, Err, sizeof Err);
	sigaction(SIGINT, &OldInt, nullptr);
	sigaction(SIGTERM, &OldTerm, nullptr);
	if (!W)
	{
		ROBOSIM_LOG(Error, TEXT("Cannot open %s: %s"), *WorldFile, UTF8_TO_TCHAR(Err));
		bFailed = true;
		return 1;
	}
	// -RobosimDataset=FOLDER keeps what the cameras see for training, -RobosimDatasetEvery=SECONDS how often.
	if (FString Dataset; FParse::Value(FCommandLine::Get(), TEXT("RobosimDataset="), Dataset))
	{
		double Every = 0.5;
		FParse::Value(FCommandLine::Get(), TEXT("RobosimDatasetEvery="), Every);
		if (Api.rs_collect(W, TCHAR_TO_UTF8(*Dataset), Every, Err, sizeof Err))
			ROBOSIM_LOG(Error, TEXT("No training data: %s"), UTF8_TO_TCHAR(Err));
	}
	Opened = W;
	ROBOSIM_LOG(Display, TEXT("Opened world %s"), UTF8_TO_TCHAR(Api.rs_world_name(W)));

	const double Dt = Api.rs_step_size_ns(W) * 1e-9;
	double Deadline = FPlatformTime::Seconds();
	double WindowStart = Deadline, WindowSim = 0, Busy = 0;
	int32 WindowSteps = 0;
	while (!bStop)
	{
		if (HoldAt != MAX_int64 && Api.rs_sim_time_ns(W) >= HoldAt)
		{
			bHeld = true;
			while (!bStop && Api.rs_sim_time_ns(W) >= HoldAt)
			{
				TFunction<void(rs_world*)> Meanwhile;
				while (Edits.Dequeue(Meanwhile)) Meanwhile(W);
				FPlatformProcess::SleepNoStats(0.0001f);
			}
			bHeld = false;
			Deadline = FMath::Max(Deadline, FPlatformTime::Seconds()); // steps keep their distance: an autopilot has to keep up
		}
		const double Rate = Pace == 0 ? Api.rs_requested_rtf(W) : FMath::Max(Pace.load(), 0.0);
		const bool bPaused = Api.rs_paused(W) != 0;
		if (Rate > 0 || bPaused)
		{
			const double Wait = Deadline - FPlatformTime::Seconds();
			if (Wait > 0) FPlatformProcess::SleepNoStats(Wait);
			else if (Wait < -0.1) Deadline = FPlatformTime::Seconds(); // too far behind to catch up
			Deadline += Rate > 0 ? Dt / Rate : Dt;
		}
		TFunction<void(rs_world*)> Edit;
		while (Edits.Dequeue(Edit)) Edit(W);
		if (HoldAt != MAX_int64)
		{
			int64_t Time = 0;
			BeforePoses.SetNum(int32(Api.rs_poses(W, nullptr, 0, nullptr)));
			BeforePoses.SetNum(FMath::Min(BeforePoses.Num(), int32(Api.rs_poses(W, BeforePoses.GetData(), size_t(BeforePoses.Num()), &Time))));
			BeforeTime = Time;
		}
		const double Before = FPlatformTime::Seconds();
		if (Api.rs_step(W, 1) != 0)
		{
			ROBOSIM_LOG(Error, TEXT("The simulation stopped"));
			break;
		}
		const double After = FPlatformTime::Seconds();
		Busy += After - Before;
		++WindowSteps;
		if (After - WindowStart >= 1.0)
		{
			const double Sim = Api.rs_sim_time_ns(W) * 1e-9;
			Rtf = (Sim - WindowSim) / (After - WindowStart);
			StepMs = Busy / WindowSteps * 1e3;
			WindowSim = Sim;
			WindowStart = After;
			Busy = 0;
			WindowSteps = 0;
		}
	}
	return 0;
}
