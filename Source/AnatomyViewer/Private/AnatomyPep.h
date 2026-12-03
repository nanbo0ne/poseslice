#pragma once

#include "AnatomyFbx.h"

// Reads the static pose in a Celsys Pose Studio PEP file.
bool LoadAnatomyPepPose(const FString& Filename, FAnatomyFbxClip& Out, FString& Error);
