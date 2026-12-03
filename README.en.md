# PoseSlice

[한국어](README.md) · English · [日本語](README.ja.md) · [简体中文](README.zh-CN.md)

PoseSlice is a Windows viewer for cross-sections of a posed 3D anatomy model. Move a joint or pause an animation to examine the bones, muscles and organs at that frame.

## Windows download

[Full Windows x64 package](https://github.com/nanbo0ne/poseslice/releases/download/v0.3.3/PoseSlice-v0.3.3-Windows-x64.zip) · [v0.3.3 source code](https://github.com/nanbo0ne/poseslice/tree/v0.3.3)

Extract the entire ZIP into one folder and run `解剖检查器.exe`. The package includes the model and the application. A separate Unreal Engine installation is not required.

## Features

- Move and rotate the unbounded main plane, or add circular planes for local sections. Each disc has its own radius and each plane has its own separation distance.
- Import PEP poses or play and pause compatible FBX animations with keyframes. Anatomical and segmented mannequin modes share the current pose.
- Sections are computed from tissue meshes in their current pose. Tissue layers and approximate fill can be toggled separately. Skin rendering uses subsurface scattering, with optional hardware ray tracing on supported GPUs.
- The interface supports Korean, Japanese, English and Simplified Chinese.

## Build

Building requires Windows x64, Unreal Engine 5.8, a compatible Visual Studio C++ toolchain and the Windows SDK. Supply separately licensed model, texture, environment and rig data under `AnatomyData/` in the project root. These data are not included in the Git repository.

Run the input check and packaging commands in PowerShell. Set `-EngineRoot` to your local engine installation.

```powershell
.\Build-Windows.ps1 -Check
.\Build-Windows.ps1 -EngineRoot "D:\UE_5.8"
```

## Medical disclaimer and limitation of liability

PoseSlice is intended solely as a visual reference for art, animation and 3D visualization. Organ positions, tissue thickness, pose deformation, contact and fill depend on the source model and the algorithms. Structures may be missing, overlap or appear at the wrong scale or position. These limitations also apply to screenshots, videos, exports and derivative works. They cannot establish the condition of any individual.

The software is not provided as a medical device and has not been clinically validated. It provides no medical advice and cannot replace professional judgment or clinical training. Do not use it for diagnosis, treatment, screening, planning surgery or other procedures, emergency decisions, or any decision affecting personal safety.

The software and its outputs are provided as is. To the fullest extent permitted by applicable law, the authors, contributors and distributors disclaim all express or implied warranties of accuracy, completeness, reliability and fitness for a particular purpose. Users are responsible for independently evaluating and verifying results and for their use, interpretation, distribution and decisions based on them. To the fullest extent permitted by applicable law, the authors, contributors and distributors accept no liability for direct or indirect loss, loss of data or personal injury arising from the use of, inability to use, or reliance on the software or its outputs. Nothing in this notice excludes or limits liability that applicable law does not allow to be excluded or limited.

## Third-party components

The FBX importer uses ufbx. Its copyright notice and license are in [ufbx.LICENSE](Source/AnatomyViewer/Private/ThirdParty/ufbx.LICENSE). Models, textures, environment assets and engine components are subject to their respective licenses.
