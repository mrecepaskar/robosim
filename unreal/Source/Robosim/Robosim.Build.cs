using System.IO;
using UnrealBuildTool;

public class Robosim : ModuleRules
{
	public Robosim(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		bUseUnity = false; // helpers of the same name in several files must not meet when some of them have changed
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine" });
		PrivateDependencyModuleNames.AddRange(new[] {
			"InputCore", "ApplicationCore", "Slate", "SlateCore", "MeshDescription", "StaticMeshDescription", "ImageCore", "RHI", "RenderCore", "AudioMixer", "SignalProcessing", "Json" });
		// Only the C header. The core itself is loaded at run time, see RobosimCore.cpp.
		PrivateIncludePaths.Add(Path.GetFullPath(Path.Combine(ModuleDirectory, "../../../include")));
	}
}
