#pragma once

#include "CoreMinimal.h"

class FRobosimEditor;

/**
 * Lets another program of the same user look through and work the window: -RobosimRemote=FOLDER.
 * The program writes N.ask (N counts up from 1; written elsewhere and renamed, so that it is whole), one command with its
 * words parted by tabs, and gets N.answer: "ok" or "error", then the answer in further lines. Metres and degrees, z up.
 *
 *   state                                     look  X Y Z  AT_X AT_Y AT_Z [MODEL]       focus NAME
 *   (look with a model: the same way to where it is now, and the eye goes along with it until the next picture is taken)
 *   shot FILE.jpg WIDTH [plain]               (plain: without the panels)
 *   weather VISIBILITY RAIN CLOUDS WET SNOW SNOW_COVER      sun HEIGHT DIRECTION
 *   show trails|names|wind|radio|map 0|1      (drawn over the picture)
 *   select [NAME]    undo    redo             save FILE.sdf                     open FILE
 *
 * api/robosim_mcp.py uses it. A folder and not a port: only the user's own programs can write there.
 */
class FRobosimRemote
{
public:
	FRobosimRemote(FRobosimEditor& InEditor, const FString& InFolder) : Editor(InEditor), Folder(InFolder) {}
	~FRobosimRemote();
	void Tick();

private:
	bool Run(const TArray<FString>& Words, FString& Answer); // false: an error, or nothing yet while bBusy
	void Reply(bool bOk, const FString& Text);
	void Shoot(const FString& File, int32 Width, bool bPlain);

	FRobosimEditor& Editor;
	FString Folder;
	int32 Next = 1;
	bool bBusy = false; // a picture is on its way
	FDelegateHandle Shot;
	double GiveUp = 0;
	void Leave(); // the model that the eye went along with
	bool bAlong = false;
	double Along = 0;
	FString Before; // whom the user follows
};
