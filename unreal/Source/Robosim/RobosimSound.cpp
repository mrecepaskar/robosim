#include "RobosimSound.h"

#include "AudioDevice.h"
#include "Engine/World.h"

/** Shared with the thread that fills the loudspeakers. */
struct FRobosimEars
{
	FCriticalSection Lock;
	const FRobosimApi* Api = nullptr;
	rs_world* World = nullptr;
	rs_pose Head{};
};

namespace
{
	class FRobosimSoundGenerator : public ISoundGenerator
	{
	public:
		explicit FRobosimSoundGenerator(TSharedPtr<FRobosimEars, ESPMode::ThreadSafe> InEars) : Ears(MoveTemp(InEars)) {}
		virtual int32 OnGenerateAudio(float* Out, int32 NumSamples) override
		{
			FScopeLock Scope(&Ears->Lock);
			if (Ears->World) Ears->Api->rs_listen(Ears->World, &Ears->Head, Out, NumSamples / 2);
			else FMemory::Memzero(Out, NumSamples * sizeof(float));
			return NumSamples;
		}
		virtual int32 GetDesiredNumSamplesToRenderPerCallback() const override { return 1024; }

	private:
		TSharedPtr<FRobosimEars, ESPMode::ThreadSafe> Ears;
	};
}

URobosimSound* URobosimSound::Create(AActor& Owner)
{
	if (!Owner.GetWorld()->GetAudioDeviceRaw()) return nullptr;
	URobosimSound* Made = NewObject<URobosimSound>(&Owner);
	Made->Ears = MakeShared<FRobosimEars, ESPMode::ThreadSafe>();
	Made->NumChannels = 2;
	Made->bAllowSpatialization = false; // the core has done it
	Made->bIsUISound = true;            // it knows by itself when the world stands still
	Made->bAutoActivate = false;
	Made->SetupAttachment(Owner.GetRootComponent());
	Made->RegisterComponent();
	Made->Start();
	ROBOSIM_LOG(Display, TEXT("Sound is on"));
	return Made;
}

bool URobosimSound::Init(int32& SampleRate)
{
	SampleRate = 48000;
	NumChannels = 2;
	return true;
}

ISoundGeneratorPtr URobosimSound::CreateSoundGenerator(const FSoundGeneratorInitParams& InParams)
{
	return ISoundGeneratorPtr(new FRobosimSoundGenerator(Ears));
}

void URobosimSound::Hear(const FRobosimApi& Api, rs_world* World, const FTransform& Head)
{
	FScopeLock Scope(&Ears->Lock);
	Ears->Api = &Api, Ears->World = World, Ears->Head = RobosimFrames::Pose(Head);
}

void URobosimSound::Forget()
{
	FScopeLock Scope(&Ears->Lock);
	Ears->World = nullptr;
}
