#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "RobosimCore.h"
#include "RobosimSound.generated.h"

struct FRobosimEars;

/** Plays what the core hears at the place of the viewer. */
UCLASS()
class URobosimSound : public USynthComponent
{
	GENERATED_BODY()

public:
	/** Null when Unreal runs without sound. */
	static URobosimSound* Create(AActor& Owner);
	/** Once a frame: who hears, where. */
	void Hear(const FRobosimApi& Api, rs_world* World, const FTransform& Head);
	/** Before the world closes. Afterwards nobody asks it any more. */
	void Forget();

protected:
	virtual bool Init(int32& SampleRate) override;
	virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& InParams) override;

private:
	TSharedPtr<FRobosimEars, ESPMode::ThreadSafe> Ears;
};
