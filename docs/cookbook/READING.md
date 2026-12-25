# Reading list, and how it was read

"All SLAM papers" would be tens of thousands. This is a core set: 71 papers and 34 code bases, chosen because the chapters need them.

**How they were read (24 December 2026).** Each paper's text was extracted from the PDF. Four AI reading assistants, one per field, went through papers and source and wrote
notes with equation numbers and `file:line` references; the chapters were written from those notes. Key equations were compared with the rendered pages or with the
code. Of the remarks "paper against code", eighteen of the most striking were looked up a second time in the source, and all held. The code was read, not run (except FAST-LIO2, GLIM and Cartographer,
which this project runs). Surveys and long works were read for the parts the chapters use.

**Not available:** the MSCKF paper (Mourikis, Roumeliotis 2007: download refused; its mathematics follows the OpenVINS documentation and code); the papers of Scan Context, DBoW2 and OpenVINS;
source of GenZ-ICP, X-ICP, Traj-LO, RESPLE, STD, OverlapNet, MapClosures, KISS-Matcher, PTAM, Basalt, VINS-Fusion, SuperGlue, RAFT, VGGT, iMAP.

**Not covered:** radar, event cameras (one survey read), multi-robot, dynamic scenes, semantic SLAM, submarine and GPS-aided work, commercial systems.

The PDFs and sources are not in this repository (copyright, licences, size). On w1 they are in `~/datasets/slam_library`; the reading notes in its `notes/` folder.

## Papers

| | arXiv |
|---|---|
| Solà et al., A micro Lie theory for state estimation in robotics | [1812.01537](https://arxiv.org/abs/1812.01537) |
| Solà, Quaternion kinematics for the error-state Kalman filter | [1711.02508](https://arxiv.org/abs/1711.02508) |
| Cadena et al., Past, Present, and Future of SLAM | [1606.05830](https://arxiv.org/abs/1606.05830) |
| Forster et al., On-Manifold Preintegration | [1512.02363](https://arxiv.org/abs/1512.02363) |
| Rosen et al., SE-Sync | [1612.07386](https://arxiv.org/abs/1612.07386) |
| Yang et al., Graduated Non-Convexity | [1909.08605](https://arxiv.org/abs/1909.08605) |
| Yang et al., TEASER | [2001.07715](https://arxiv.org/abs/2001.07715) |
| Xu, Zhang, FAST-LIO | [2010.08196](https://arxiv.org/abs/2010.08196) |
| Xu et al., FAST-LIO2 | [2107.06829](https://arxiv.org/abs/2107.06829) |
| Shan et al., LIO-SAM | [2007.00258](https://arxiv.org/abs/2007.00258) |
| Ye et al., LIO-mapping | [1904.06993](https://arxiv.org/abs/1904.06993) |
| Vizzo et al., KISS-ICP | [2209.15397](https://arxiv.org/abs/2209.15397) |
| Dellenbach et al., CT-ICP | [2109.12979](https://arxiv.org/abs/2109.12979) |
| Chen et al., DLIO | [2203.03749](https://arxiv.org/abs/2203.03749) |
| Koide et al., GLIM | [2407.10344](https://arxiv.org/abs/2407.10344) |
| Yuan et al., VoxelMap | [2109.07082](https://arxiv.org/abs/2109.07082) |
| Liu, Zhang, BALM | [2010.08215](https://arxiv.org/abs/2010.08215) |
| Liu et al., BALM2 | [2209.08854](https://arxiv.org/abs/2209.08854) |
| Liu et al., HBA | [2209.11939](https://arxiv.org/abs/2209.11939) |
| Tuna et al., X-ICP | [2211.16335](https://arxiv.org/abs/2211.16335) |
| Guadagnino et al., KISS-SLAM | [2503.12660](https://arxiv.org/abs/2503.12660) |
| Pan et al., PIN-SLAM | [2401.09101](https://arxiv.org/abs/2401.09101) |
| Lee et al., LiDAR odometry survey | [2312.17487](https://arxiv.org/abs/2312.17487) |
| Yuan et al., STD | [2209.12435](https://arxiv.org/abs/2209.12435) |
| Chen et al., OverlapNet | [2105.11344](https://arxiv.org/abs/2105.11344) |
| Lin, Zhang, R3LIVE | [2109.07982](https://arxiv.org/abs/2109.07982) |
| Zheng et al., FAST-LIVO2 | [2408.14035](https://arxiv.org/abs/2408.14035) |
| Ferrari et al., MAD-ICP | [2405.05828](https://arxiv.org/abs/2405.05828) |
| Mur-Artal et al., ORB-SLAM | [1502.00956](https://arxiv.org/abs/1502.00956) |
| Mur-Artal, Tardós, ORB-SLAM2 | [1610.06475](https://arxiv.org/abs/1610.06475) |
| Campos et al., ORB-SLAM3 | [2007.11898](https://arxiv.org/abs/2007.11898) |
| Engel et al., Direct Sparse Odometry | [1607.02565](https://arxiv.org/abs/1607.02565) |
| Qin et al., VINS-Mono | [1708.03852](https://arxiv.org/abs/1708.03852) |
| Qin et al., VINS-Fusion | [1901.03638](https://arxiv.org/abs/1901.03638) |
| Usenko et al., Basalt | [1904.06504](https://arxiv.org/abs/1904.06504) |
| Rosinol et al., Kimera | [1910.02490](https://arxiv.org/abs/1910.02490) |
| Zhou et al., SfMLearner | [1704.07813](https://arxiv.org/abs/1704.07813) |
| DeTone et al., SuperPoint | [1712.07629](https://arxiv.org/abs/1712.07629) |
| Sarlin et al., SuperGlue | [1911.11763](https://arxiv.org/abs/1911.11763) |
| Lindenberger et al., LightGlue | [2306.13643](https://arxiv.org/abs/2306.13643) |
| Arandjelović et al., NetVLAD | [1511.07247](https://arxiv.org/abs/1511.07247) |
| Keetha et al., AnyLoc | [2308.00688](https://arxiv.org/abs/2308.00688) |
| Teed, Deng, RAFT | [2003.12039](https://arxiv.org/abs/2003.12039) |
| Teed, Deng, DROID-SLAM | [2108.10869](https://arxiv.org/abs/2108.10869) |
| Teed et al., DPVO | [2208.04726](https://arxiv.org/abs/2208.04726) |
| Wang et al., DUSt3R | [2312.14132](https://arxiv.org/abs/2312.14132) |
| Murai, Dexheimer, Davison, MASt3R-SLAM | [2412.12392](https://arxiv.org/abs/2412.12392) |
| Wang et al., VGGT | [2503.11651](https://arxiv.org/abs/2503.11651) |
| Mildenhall et al., NeRF | [2003.08934](https://arxiv.org/abs/2003.08934) |
| Sucar et al., iMAP | [2103.12352](https://arxiv.org/abs/2103.12352) |
| Zhu et al., NICE-SLAM | [2112.12130](https://arxiv.org/abs/2112.12130) |
| Kerbl et al., 3D Gaussian Splatting | [2308.04079](https://arxiv.org/abs/2308.04079) |
| Keetha et al., SplaTAM | [2312.02126](https://arxiv.org/abs/2312.02126) |
| Matsuki et al., Gaussian Splatting SLAM | [2312.06741](https://arxiv.org/abs/2312.06741) |
| Kim, Won, InstantGS | [2612.29510](https://arxiv.org/abs/2612.29510) |
| Liu et al., Voxel-SLAM | [2410.08935](https://arxiv.org/abs/2410.08935) |
| FAST-LIVO2 on limited computers | [2501.13876](https://arxiv.org/abs/2501.13876) |
| Wang et al., TartanAir | [2003.14338](https://arxiv.org/abs/2003.14338) |
| Gallego et al., Event-based vision survey | [1904.08405](https://arxiv.org/abs/1904.08405) |
| Hess et al., Real-time loop closure in 2D lidar SLAM (Cartographer) | ICRA 2016 |
| Lee et al., GenZ-ICP | [2411.06766](https://arxiv.org/abs/2411.06766) |
| Lim et al., KISS-Matcher | [2409.15615](https://arxiv.org/abs/2409.15615) |
| Gupta et al., MapClosures | [2501.07399](https://arxiv.org/abs/2501.07399) |
| Zheng, Zhu, Traj-LO | [2309.13842](https://arxiv.org/abs/2309.13842) |
| Cao et al., RESPLE | [2504.11580](https://arxiv.org/abs/2504.11580) |
| MOLA | [2407.20465](https://arxiv.org/abs/2407.20465) |
| Potokar, Kaess, component study of lidar odometry | [2507.16000](https://arxiv.org/abs/2507.16000) |
| Hilti SLAM challenge 2023 | [2404.09765](https://arxiv.org/abs/2404.09765) |
| Gupta et al., information-aware odometry and retroactive loops | [2607.13516](https://arxiv.org/abs/2607.13516) |
| Zhang, Singh, LOAM (RSS 2014) | – |
| Segal et al., Generalized-ICP (RSS 2009) | – |
| Kaess et al., iSAM2 (IJRR 2012) | – |
| Dellaert, Kaess, Factor Graphs for Robot Perception (2017) | – |
| Klein, Murray, PTAM (ISMAR 2007) | – |

## Books and texts to go on with
From memory, not read for this book: Thrun, Burgard, Fox, *Probabilistic Robotics*; Barfoot, *State Estimation for Robotics*; Hartley, Zisserman, *Multiple View Geometry*; the *SLAM Handbook* project.

## Source code

| repository | commit read |
|---|---|
| [A-LOAM](https://github.com/HKUST-Aerial-Robotics/A-LOAM) | `e51f88c` |
| [BALM](https://github.com/hku-mars/BALM) | `5dc1bf9` |
| [DBoW2](https://github.com/dorian3d/DBoW2) | `3924753` |
| [DPVO](https://github.com/princeton-vl/DPVO) | `0ac95b6` |
| [DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM) | `2dfd39f` |
| [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) | `0d2c034` |
| [HBA](https://github.com/hku-mars/HBA) | `a0cdd47` |
| [Kimera-VIO](https://github.com/MIT-SPARK/Kimera-VIO) | `ce8c59b` |
| [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) | `0be1fbe` |
| [LightGlue](https://github.com/cvg/LightGlue) | `5a650c4` |
| [MASt3R-SLAM](https://github.com/rmurai0610/MASt3R-SLAM) | `e6f4e3d` |
| [MonoGS](https://github.com/muskie82/MonoGS) | `6c9254c` |
| [ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) | `4452a3c` |
| [PIN_SLAM](https://github.com/PRBonn/PIN_SLAM) | `e2b7fbf` |
| [SE-Sync](https://github.com/david-m-rosen/SE-Sync) | `9b631b6` |
| [SplaTAM](https://github.com/spla-tam/SplaTAM) | `da6bbcd` |
| [TEASER-plusplus](https://github.com/MIT-SPARK/TEASER-plusplus) | `52a9c52` |
| [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) | `90dabb5` |
| [VoxelMap](https://github.com/hku-mars/VoxelMap) | `d787ee8` |
| [ceres-solver](https://github.com/ceres-solver/ceres-solver) | `c32e2b0` |
| [ct_icp](https://github.com/jedeschaud/ct_icp) | `eeea4ca` |
| [direct_lidar_inertial_odometry](https://github.com/vectr-ucla/direct_lidar_inertial_odometry) | `fc8d183` |
| [dso](https://github.com/JakobEngel/dso) | `7b0c99f` |
| [g2o](https://github.com/RainerKuemmerle/g2o) | `fd65627` |
| [kiss-icp](https://github.com/PRBonn/kiss-icp) | `1ffa7d7` |
| [kiss-slam](https://github.com/PRBonn/kiss-slam) | `3d4d1fa` |
| [nice-slam](https://github.com/cvg/nice-slam) | `7af15cc` |
| [open_vins](https://github.com/rpng/open_vins) | `6948812` |
| [scancontext](https://github.com/gisbi-kim/scancontext) | `9367283` |
| [small_gicp](https://github.com/koide3/small_gicp) | `a8f2a42` |
| FAST_LIO (as built in `waxz/fastlio-dev`) | `7cc4175` |
| GLIM, gtsam_points, GTSAM (as built in `waxz/glim-dev`) | see that repository |
| Cartographer | GitHub master, December 2026 |

## Notes
Chapter 28 rests on two reading notes with file and line numbers (`anatomy_lidar.md`, `anatomy_visual.md`), chapter 29 on `benchmarks.md` (web pages seen on 24 December 2026, with a list of what could not be verified). They are kept with the papers, outside the repository, in `~/datasets/slam_library/notes`.

Chapter 30: the guides of Cartographer, GLIM, LIO-SAM, OpenVINS, Kalibr, DSO, RTAB-Map and Ceres (copies in `~/datasets/slam_library/guides`), six papers on failure detection (`diag_*.pdf`: CorAl, corruptions, SuperLoc, DLIOM, SLAMFuse, indoor failures; read in the parts that are cited, not in full) and about twenty issue threads of the projects, seen on 24 December 2026.

Chapter 31: VILENS-MC (2109.05975, tables and evaluation) and the dataset's paper (2112.08854); the rest is our own measurement of 24 December 2026.

Chapters 21 and 33 (additions of 25 and 26 December 2026): InstantGS `e2a14b9` and PERF-GS `ff964b0` were built and run, VIGS-SLAM only read; Voxel-SLAM `70fc8a2` and FAST-LIVO2 `0d2c034` were run with unchanged sources (`waxz/voxelslam-dev`, `waxz/fastlivo2-dev`). Of the papers added then, the abstracts and tables that are cited, not every page.

## Licences: what you may copy
| free to reuse (keep the notice) | copyleft: linking or copying makes your code GPL | not for commercial use |
|---|---|---|
| KISS-ICP, KISS-SLAM, CT-ICP, DLIO, small_gicp, GLIM, PIN-SLAM, DPVO (MIT); LIO-SAM, DROID-SLAM, GTSAM, most of g2o, Ceres, Kimera-VIO (BSD); Cartographer, NICE-SLAM, LightGlue, InstantGS (Apache-2.0) | FAST-LIO2, FAST-LIVO2, BALM, HBA, Voxel-SLAM (GPL-2); ORB-SLAM3, DSO, VINS-Mono, OpenVINS (GPL-3) | Scan Context (CC BY-NC-SA), DUSt3R, MASt3R-SLAM, 3DGS, MonoGS, parts of SplaTAM, SuperPoint's weights |

A reading of the licence files, not legal advice.
