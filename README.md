<div align="center">

<img src="docs/images/logo.png" alt="MA-LOAM Logo" width="185" />

# MA-LOAM: Model-Aware LiDAR Odometry and Mapping

**Improving Indoor SLAM Accuracy by Robustly Leveraging Building Information Models (BIM)**

[![ROS](https://img.shields.io/badge/ROS-C%2B%2B%20%7C%20Catkin-22314E?style=flat-square&logo=ros&logoColor=white)](http://wiki.ros.org/)
[![Base](https://img.shields.io/badge/Built%20on-A--LOAM%20%7C%20Ceres%20%7C%20CGAL%20%7C%20PCL-2CA59D?style=flat-square)](#prerequisites-and-dependencies)
[![Thesis](https://img.shields.io/badge/M.Sc.%20Thesis-TUM%20CMS%20(2022)-0065BD?style=flat-square)](#thesis-and-citation)
[![License: MIT](https://img.shields.io/badge/License-MIT-F59E0B?style=flat-square)](package.xml)

<p align="center">
  <a href="#overview">Overview</a> •
  <a href="#methodology">Methodology</a> •
  <a href="#experimental-results">Results</a> •
  <a href="#computational-performance">Runtime</a> •
  <a href="#installation-and-building">Installation</a> •
  <a href="#usage">Usage</a> •
  <a href="#trajectory-evaluation">Evaluation</a> •
  <a href="#thesis-and-citation">Citation</a>
</p>

</div>

---

> **TL;DR — Key Results:** By jointly optimizing LiDAR edge/surface features alongside **cluster-extracted point-to-mesh correspondences** against an existing 3D BIM/CAD prior, **MA-LOAM** reduces odometry translation RMSE by **83.5%–99.2%** and rotation RMSE by **83.0%–97.7%** compared to standard A-LOAM—even when using an *empty* building model inside a cluttered, post-disaster office with moving pedestrians (**0.181 m** vs. **3.594 m** RMSE, a **95.0%** error reduction).

<div align="center">

| Benchmark Scenario (Velodyne VLP-16) | MA-LOAM RMSE | Cluster ICP RMSE | A-LOAM RMSE | Reduction vs. A-LOAM |
| :--- | :---: | :---: | :---: | :---: |
| **Office EG — Post-Disaster + Moving People** *(empty BIM prior)* | **0.181 m** / **5.56°** | 0.333 m / 7.47° | 3.594 m / 32.70° | **-95.0%** trans · **-83.0%** rot |
| **Office EG — Post-Disaster, Static** *(empty BIM prior)* | **0.152 m** / **4.24°** | 0.261 m / 5.90° | 1.900 m / 25.62° | **-92.0%** trans · **-83.5%** rot |
| **Office EG — Furnished Reality** *(empty BIM prior)* | **0.122 m** / **1.79°** | 0.128 m / 1.99° | 0.739 m / 18.79° | **-83.5%** trans · **-90.5%** rot |
| **Office EG — Empty + Moving People** *(empty BIM prior)* | **0.028 m** / **0.85°** | 0.033 m / 0.84° | 3.774 m / 36.96° | **-99.2%** trans · **-97.7%** rot |
| **Haus FZK — Furnished Scan vs. Unfurnished BIM** | **0.191 m** / **2.16°** | 0.192 m / 2.65° | 1.490 m / 16.92° | **-87.2%** trans · **-87.2%** rot |

</div>

---

## Overview

Accurate localization is the foundation of Simultaneous Localization and Mapping (SLAM) and autonomous indoor navigation. While indoor environments lack reliable GPS signals, most modern buildings already possess a **Building Information Model (BIM)** or 3D CAD model. Leveraging this prior eliminates or supplements costly Indoor Positioning System (IPS) infrastructure (Wi-Fi, Bluetooth, UWB beacons)—at zero additional hardware cost.

However, real indoor environments **rarely match their design models**: furniture, clutter, temporary structures, structural damage, and moving people introduce massive scan-to-model discrepancies that break naive registration.

**MA-LOAM** extends [A-LOAM](https://github.com/HKUST-Aerial-Robotics/A-LOAM) (an advanced implementation of [LOAM](https://www.ri.cmu.edu/pub_files/2014/7/Ji_LidarMapping_RSS2014_v8.pdf)) with a robust, multi-stage point-to-mesh pipeline directly in the odometry module:

- **Detail-Preserving Mesh Feature Extraction:** Combines 3D Cartesian voxelization, k-NN PCA surface normal estimation, and Silhouette-optimized K-Means clustering (inspired by [Cluster ICP](https://doi.org/10.1007/s10514-018-9705-5)) to compress dense LiDAR scans while retaining sharp geometric structure.
- **Direct Continuous Mesh Queries (No Lossy Discretization):** Stores the reference BIM/CAD STL mesh inside a CGAL **AABB tree** with an embedded **KD-tree** for fast exact closest-point-on-mesh lookups.
- **Three-Tier Outlier Rejection:** Resilient to severe scan-to-model mismatches and dynamic obstacles via *(1)* minimum cluster cardinality pruning, *(2)* point-to-mesh distance thresholding (*d*<sub>M</sub> ≤ 2.0 m), and *(3)* robust Huber loss kernels during optimization.
- **Joint Pose Optimization:** Solves simultaneously over LOAM edge, planar surface, and BIM point-to-mesh residuals using unit-quaternion parameterization in Ceres Solver—improving both **10 Hz odometry** and downstream **1 Hz 3D mapping**.
- **Deep Global Registration (DGR) Initialization:** Evaluates and integrates [DGR](https://github.com/chrischoy/DeepGlobalRegistration) (with FCGF features, updated for Open3D 0.13+) to obtain an initial global pose estimate without manual initialization.

---

## Methodology

### High-Level Architecture

MA-LOAM augments the odometry frontend of LOAM while leaving the downstream 1 Hz mapping and 10 Hz transform integration modules structurally unchanged—allowing map generation to directly benefit from drift-reduced odometry poses.

<p align="center">
  <img src="docs/images/approach.png" alt="MA-LOAM System Architecture" width="90%" />
  <br />
  <sub><b>System overview:</b> At <i>t = 0</i>, Global Registration estimates the initial pose in the BIM coordinate frame; for <i>t = 1…</i>, Model-Aware Odometry fuses scan-to-scan and scan-to-mesh constraints at 10 Hz, feeding undistorted scans to 1 Hz mapping.</sub>
</p>

### Model-Aware Odometry Pipeline

<p align="center">
  <img src="docs/images/odometry_pipeline.png" alt="MA-LOAM Odometry Pipeline" width="92%" />
  <br />
  <sub><b>Odometry frontend:</b> Registered scans branch into parallel LOAM edge/surface extraction and voxelized normal-clustered mesh feature extraction, fused via joint robust optimization against the environment mesh BVH.</sub>
</p>

### 1. Cluster-Based Mesh Feature Extraction

Naive voxel-grid downsampling collapses all points within a voxel into a single centroid, destroying corners and multi-surface geometry. Instead, MA-LOAM estimates surface normals (k-NN PCA) and runs **K-Means clustering** over normal/curvature features inside each occupied voxel, selecting the optimal cluster count via the **Silhouette coefficient** and merging clusters whose normal difference falls within *ε*<sub>merge</sub>. Clusters with fewer than *n*<sub>pt,min</sub> points are discarded as noise (first outlier rejection stage).

<p align="center">
  <img src="docs/images/clustering_comparison.png" alt="Clustering Comparison" width="88%" />
  <br />
  <sub><b>Preserving local geometry during downsampling:</b> Simple voxel collapse merges distinct planes into a floating centroid (Case A, left), whereas normal-based K-Means retains each distinct planar surface.</sub>
</p>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/mesh_features_rviz.png" alt="Clustered Mesh Features in RViz" width="100%" />
      <br />
      <sub><b>Mesh features (RViz):</b> Per-voxel color-coded surface normals collapsed into green square feature centroids.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/loam_features_rviz.png" alt="LOAM Edge and Surface Features in RViz" width="100%" />
      <br />
      <sub><b>LOAM features (RViz):</b> Indoor VLP-16 scan showing extracted edge/corner features (red cubes) and planar surface features (green spheres).</sub>
    </td>
  </tr>
</table>

### 2. Accelerated Point-to-Mesh Correspondences

Using semantic BIM filtering (e.g., excluding dynamic doors, windows, and glass), the static structural mesh is loaded directly as an STL triangle soup into a **CGAL AABB tree** accelerated by an internal KD-tree. For each transformed mesh feature *j*, the nearest mesh vertex *n* defines a search bounding box of size *d* that prunes triangle intersection tests to only the local relevant faces—yielding the exact closest point *l* on the continuous mesh surface. Any correspondence exceeding the distance threshold (*d*<sub>M,th</sub> = 2.0 m) is dropped (second outlier rejection stage).

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/mesh_correspondence_1.png" alt="Mesh Correspondence Step 1" width="95%" />
      <br />
      <sub><b>Step 1:</b> Query nearest mesh vertex <i>n</i> at distance <i>d</i> from mesh feature <i>j</i> and build an axis-aligned bounding box.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/mesh_correspondence_2.png" alt="Mesh Correspondence Step 2" width="95%" />
      <br />
      <sub><b>Step 2:</b> Intersect only the highlighted local mesh faces to recover exact point-to-mesh pair <i>(j, l)</i>.</sub>
    </td>
  </tr>
</table>

### 3. Joint Non-Linear Optimization

Edge correspondences (*F*<sub>E</sub>), planar surface correspondences (*F*<sub>S</sub>), and point-to-mesh correspondences (*F*<sub>M</sub>) are jointly minimized with respect to the unit quaternion *Q* (3-DoF manifold parameterization, avoiding gimbal lock) and translation *T* using Levenberg–Marquardt in Ceres Solver with a robust Huber loss *ρ*(·) (third outlier rejection stage):

```math
f(Q, T) = \frac{\lambda_{\mathcal{M}} |\mathcal{F}_{\mathcal{M}}|}{\Lambda_{\mathcal{C}}} \sum_{i \in \mathcal{F}_{\mathcal{M}}} \rho\left(\|d_{\mathcal{M}}(Q, T)_i\|^2\right) + \frac{\lambda_{\mathcal{E}} |\mathcal{F}_{\mathcal{E}}|}{\Lambda_{\mathcal{C}}} \sum_{i \in \mathcal{F}_{\mathcal{E}}} \rho\left(\|d_{\mathcal{E}}(Q, T)_i\|^2\right) + \frac{\lambda_{\mathcal{S}} |\mathcal{F}_{\mathcal{S}}|}{\Lambda_{\mathcal{C}}} \sum_{i \in \mathcal{F}_{\mathcal{S}}} \rho\left(\|d_{\mathcal{S}}(Q, T)_i\|^2\right)
```

where the point-to-mesh residual and normalizing factor are defined as:

```math
d_{\mathcal{M}} = \left(R^{W}\tilde{\mathbf{X}}_{(k,i)}^{L} + T^{W}\right) - \bar{\mathbf{X}}_{(k,l)}^{W}, \qquad \Lambda_{\mathcal{C}} = \lambda_{\mathcal{M}} |\mathcal{F}_{\mathcal{M}}| + \lambda_{\mathcal{E}} |\mathcal{F}_{\mathcal{E}}| + \lambda_{\mathcal{S}} |\mathcal{F}_{\mathcal{S}}|
```

---

## Experimental Results

### Experimental Setup

All experiments were conducted in **Gazebo** with a simulated **Velodyne VLP-16** LiDAR (with additive Gaussian range noise) on an Intel Core i7-9750H (32 GB RAM, CPU-only optimization, Ubuntu 20.04). MA-LOAM is benchmarked against standalone **Cluster ICP** (mesh-only) and standard **A-LOAM** (scan-only) using [`evo`](https://github.com/MichaelGrupp/evo) Absolute Pose Error (APE) metrics. All experiments below use **fixed default hyperparameters** (`voxel_size = 0.25 m`, `distance_threshold = 2.0 m`, `λ_E = 1.0`, `λ_S = 1.0`, `λ_M = 0.5`) without per-scene tuning.

---

### Benchmark 1: Haus FZK (Residential BIM)

A single-floor residential BIM model (~54 m closed-loop trajectory, ~1 m/s linear and ~0.5 rad/s angular velocity) tested under two conditions: **Case A** (identical furnished model for simulation and prior) and **Case B** (furnished house scanned against an **unfurnished** BIM prior).

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/env_haus_fzk_traj.png" alt="Haus FZK Furnished with Trajectory" width="92%" />
      <br />
      <sub><b>Simulation environment:</b> Furnished Haus FZK model with ground-truth trajectory (~54 m loop).</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/env_haus_fzk_clean.png" alt="Haus FZK Unfurnished BIM Prior" width="92%" />
      <br />
      <sub><b>Reference BIM prior (Case B):</b> Unfurnished Haus FZK mesh used for point-to-mesh correspondences.</sub>
    </td>
  </tr>
</table>

#### Case B Trajectory Error Comparison *(Furnished Scan vs. Unfurnished BIM Prior)*

<table>
  <tr>
    <td align="center" width="33.3%">
      <img src="docs/images/traj_haus_fzk_maloam.png" alt="Haus FZK MA-LOAM Trajectory" width="100%" />
      <br />
      <sub><b>MA-LOAM (Ours)</b><br />RMSE: <b>0.191 m</b> · Max: <b>0.539 m</b></sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/images/traj_haus_fzk_cicp.png" alt="Haus FZK Cluster ICP Trajectory" width="100%" />
      <br />
      <sub><b>Cluster ICP</b><br />RMSE: 0.192 m · Max: 1.248 m</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/images/traj_haus_fzk_loam.png" alt="Haus FZK A-LOAM Trajectory" width="100%" />
      <br />
      <sub><b>A-LOAM (Baseline)</b><br />RMSE: 1.490 m · Max: 3.575 m</sub>
    </td>
  </tr>
</table>

> [!TIP]
> **Unbiased Weighting Study:** With uniform/unbiased feature weights (presented in the thesis defense), MA-LOAM's Haus FZK Case B translation RMSE drops further from **0.191 m** to **0.114 m** (Max **0.358 m**, Mean **0.076 m**, Median **0.029 m**)—a **92.4%** reduction over A-LOAM and **40.6%** over Cluster ICP.

<details>
<summary><b>View Full Haus FZK Quantitative Error Tables (Cases A &amp; B — Translation &amp; Rotation APE)</b></summary>

#### Case A: Same Model *(Furnished Collision & Furnished BIM Prior)*

| Axis | Metric | MA-LOAM | Cluster ICP | A-LOAM |
| :--- | :--- | :---: | :---: | :---: |
| **Translation (m)** | Max | **0.59068** | 1.09831 | 3.57468 |
| | Mean | 0.05977 | **0.02886** | 1.22602 |
| | Median | 0.01530 | **0.00971** | 1.01994 |
| | Min | 0.00041 | **0.00018** | 0.16656 |
| | **RMSE** | 0.12959 | **0.08050** | 1.48961 |
| | SSE | 34.661 | **13.654** | 4839.502 |
| | Std Dev | 0.11498 | **0.07515** | 0.84606 |
| **Rotation (°)** | Max | **5.11919** | 8.71114 | 32.93067 |
| | Mean | 0.82105 | **0.46259** | 14.80294 |
| | Median | 0.37943 | **0.05421** | 13.51346 |
| | Min | 0.00354 | **0.00170** | 1.54145 |
| | **RMSE** | 1.41084 | **1.14212** | 16.91850 |
| | SSE | 4108.34 | **2748.45** | 624279.75 |
| | Std Dev | 1.14732 | **1.04425** | 8.19198 |

#### Case B: Different Models *(Furnished Collision vs. Unfurnished BIM Prior)*

| Axis | Metric | MA-LOAM | Cluster ICP | A-LOAM |
| :--- | :--- | :---: | :---: | :---: |
| **Translation (m)** | Max | **0.53914** | 1.24759 | 3.57468 |
| | Mean | 0.15582 | **0.14841** | 1.22602 |
| | Median | 0.14352 | **0.14345** | 1.01994 |
| | Min | 0.00271 | **0.00050** | 0.16656 |
| | **RMSE** | **0.19054** | 0.19189 | 1.48961 |
| | SSE | 74.646 | **74.269** | 4839.502 |
| | Std Dev | **0.10966** | 0.12164 | 0.84606 |
| **Rotation (°)** | Max | **7.25904** | 18.81018 | 32.93067 |
| | Mean | **1.71242** | 1.77060 | 14.80294 |
| | Median | 1.26108 | **1.21574** | 13.51346 |
| | Min | 0.01588 | **0.00115** | 1.54145 |
| | **RMSE** | **2.16188** | 2.64842 | 16.91850 |
| | SSE | **9609.14** | 14147.52 | 624279.75 |
| | Std Dev | **1.31960** | 1.96955 | 8.19198 |

</details>

---

### Benchmark 2: Office EG (Furniture, Heavy Disaster, and Dynamic Pedestrians)

To stress-test severe scan-to-model discrepancies and dynamic environments, an office ground-floor building was evaluated across **four escalating scenarios**—always providing only the **empty BIM shell** (doors and windows removed) as the reference prior (evaluated with Umeyama SE(3) alignment):

<table>
  <tr>
    <td align="center" width="33.3%">
      <img src="docs/images/env_office_eg_empty.png" alt="Office EG Empty BIM Model" width="100%" />
      <br />
      <sub><b>1. Empty BIM Prior</b><br />Structural shell used for mesh matching (Case A &amp; prior for B–D).</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/images/env_office_eg_furnished.png" alt="Office EG Furnished Reality" width="100%" />
      <br />
      <sub><b>2. Furnished Reality (Case B)</b><br />Desks, chairs, conference tables &amp; cabinets absent from BIM.</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/images/env_office_eg_disaster.png" alt="Office EG Heavy Disaster" width="100%" />
      <br />
      <sub><b>3. Post-Disaster (Cases C &amp; D)</b><br />Toppled furniture, heavy debris &amp; walking pedestrians.</sub>
    </td>
  </tr>
</table>

#### Case D Trajectory Error Comparison *(Heavy Disaster + Walking People — Hardest Benchmark)*

As scan-to-model mismatches and dynamic obstacles increase, pure Cluster ICP becomes noisy and oscillatory while standard A-LOAM suffers severe rotational and translational drift. By combining scan-to-scan geometric continuity with outlier-rejected mesh constraints, **MA-LOAM** maintains smooth, accurate tracking throughout the entire trajectory:

<table>
  <tr>
    <td align="center" width="33.3%">
      <img src="docs/images/traj_office_disaster_maloam.png" alt="Office EG Disaster MA-LOAM Trajectory" width="100%" />
      <br />
      <sub><b>MA-LOAM (Ours)</b><br />RMSE: <b>0.181 m</b> · Max: <b>0.442 m</b></sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/images/traj_office_disaster_cicp.png" alt="Office EG Disaster Cluster ICP Trajectory" width="100%" />
      <br />
      <sub><b>Cluster ICP</b><br />RMSE: 0.333 m · Max: 1.167 m</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/images/traj_office_disaster_loam.png" alt="Office EG Disaster A-LOAM Trajectory" width="100%" />
      <br />
      <sub><b>A-LOAM (Baseline)</b><br />RMSE: 3.594 m · Max: 6.654 m</sub>
    </td>
  </tr>
</table>

<details>
<summary><b>View Full Office EG Quantitative Error Tables (Cases A, B, C &amp; D — Translation &amp; Rotation APE)</b></summary>

#### Case A: Empty Office with Walking People *(Dynamic Obstacles)*

| Axis | Metric | MA-LOAM | Cluster ICP | A-LOAM |
| :--- | :--- | :---: | :---: | :---: |
| **Translation (m)** | Max | **0.10384** | 0.17403 | 11.29202 |
| | Mean | **0.02416** | 0.02638 | 2.79968 |
| | Median | **0.01987** | 0.02045 | 1.86459 |
| | Min | **0.00166** | 0.00225 | 0.06099 |
| | **RMSE** | **0.02835** | 0.03292 | 3.77398 |
| | SSE | **1.642** | 2.214 | 29098.280 |
| | Std Dev | **0.01482** | 0.01970 | 2.53075 |
| **Rotation (°)** | Max | **4.29223** | 5.38723 | 70.65696 |
| | Mean | 0.62659 | **0.62347** | 32.58351 |
| | Median | **0.44893** | 0.45178 | 24.57309 |
| | Min | **0.01058** | 0.01616 | 7.68082 |
| | **RMSE** | 0.84693 | **0.83714** | 36.95963 |
| | SSE | 1465.41 | **1431.73** | 2790767.28 |
| | Std Dev | 0.56980 | **0.55865** | 17.44503 |

#### Case B: Furnished Office without People *(Static Scan-to-Model Differences)*

| Axis | Metric | MA-LOAM | Cluster ICP | A-LOAM |
| :--- | :--- | :---: | :---: | :---: |
| **Translation (m)** | Max | **0.40650** | 0.54152 | 1.83982 |
| | Mean | **0.10304** | 0.10684 | 0.67989 |
| | Median | 0.08175 | **0.08098** | 0.67188 |
| | Min | 0.01823 | **0.01043** | 0.19383 |
| | **RMSE** | **0.12204** | 0.12845 | 0.73924 |
| | SSE | **31.127** | 34.484 | 1142.136 |
| | Std Dev | **0.06540** | 0.07131 | 0.29021 |
| **Rotation (°)** | Max | **8.10353** | 14.00161 | 33.95255 |
| | Mean | **1.43611** | 1.52778 | 17.37558 |
| | Median | **1.11519** | 1.16988 | 17.03962 |
| | Min | **0.04520** | 0.06539 | 4.18591 |
| | **RMSE** | **1.78901** | 1.98720 | 18.79378 |
| | SSE | **6689.17** | 8253.33 | 738201.03 |
| | Std Dev | **1.06684** | 1.27077 | 7.16209 |

#### Case C: Post-Disaster Office without People *(Heavy Clutter & Debris)*

| Axis | Metric | MA-LOAM | Cluster ICP | A-LOAM |
| :--- | :--- | :---: | :---: | :---: |
| **Translation (m)** | Max | **0.41128** | 0.97541 | 4.04521 |
| | Mean | **0.13666** | 0.19965 | 1.60318 |
| | Median | **0.12988** | 0.14740 | 1.27839 |
| | Min | **0.00768** | 0.01035 | 0.48978 |
| | **RMSE** | **0.15186** | 0.26079 | 1.90033 |
| | SSE | **62.500** | 184.307 | 9786.536 |
| | Std Dev | **0.06624** | 0.16779 | 1.02034 |
| **Rotation (°)** | Max | **18.69240** | 34.26630 | 41.21803 |
| | Mean | **3.36064** | 4.37189 | 23.81844 |
| | Median | **2.53633** | 2.75480 | 23.60456 |
| | Min | **0.20239** | 0.32532 | 4.34146 |
| | **RMSE** | **4.23524** | 5.90459 | 25.62378 |
| | SSE | **48609.90** | 94481.79 | 1779326.66 |
| | Std Dev | **2.57747** | 3.96871 | 9.44776 |

#### Case D: Post-Disaster Office with Walking People *(Heavy Clutter + Dynamic Pedestrians)*

| Axis | Metric | MA-LOAM | Cluster ICP | A-LOAM |
| :--- | :--- | :---: | :---: | :---: |
| **Translation (m)** | Max | **0.44241** | 1.16714 | 6.65412 |
| | Mean | **0.15684** | 0.24801 | 3.15676 |
| | Median | **0.13766** | 0.16296 | 2.71856 |
| | Min | **0.00975** | 0.01019 | 0.61980 |
| | **RMSE** | **0.18121** | 0.33269 | 3.59404 |
| | SSE | **80.417** | 271.062 | 31634.034 |
| | Std Dev | **0.09077** | 0.22175 | 1.71815 |
| **Rotation (°)** | Max | **20.05030** | 37.56186 | 51.88944 |
| | Mean | **4.54488** | 5.35702 | 31.33311 |
| | Median | **3.77394** | 3.91972 | 30.08085 |
| | Min | 0.32762 | **0.24966** | 6.03905 |
| | **RMSE** | **5.55773** | 7.46534 | 32.69844 |
| | SSE | **75645.57** | 136485.95 | 2618441.40 |
| | Std Dev | **3.19882** | 5.19939 | 9.35011 |

</details>

---

### 3D Mapping Quality

Even though MA-LOAM leaves the LOAM mapping backend unchanged, improved odometry estimates directly translate into cleaner, more globally consistent 3D maps. Below is the height-colored (Z-elevation) map reconstructed on **Office EG Post-Disaster (Case C)**. Notice how **A-LOAM** exhibits noticeable Z-axis elevation drift (floor shifting from red to green across the right wing) and skewed wall boundaries, whereas **MA-LOAM** preserves flat, uniform floor elevation and sharp orthogonal wall geometry.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/map_office_disaster_maloam.png" alt="MA-LOAM 3D Map" width="100%" />
      <br />
      <sub><b>MA-LOAM 3D Map (height-colored):</b> Uniform floor elevation and crisp orthogonal walls across all rooms.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/map_office_disaster_loam.png" alt="A-LOAM 3D Map" width="100%" />
      <br />
      <sub><b>A-LOAM 3D Map (height-colored):</b> Visible vertical Z-drift (red → green shift) and skewed outer walls.</sub>
    </td>
  </tr>
</table>

<div align="center">

| ICP Overlap Threshold | Error Metric | MA-LOAM | A-LOAM | Improvement |
| :---: | :---: | :---: | :---: | :---: |
| **≤ 0.1 m** *(inlier surfaces)* | Mean Error | **0.01130 m** | 0.01346 m | **-16.1%** |
| | Std Dev | 0.04342 m | **0.04186 m** | — |
| **∞** *(all points)* | Mean Error | **0.49799 m** | 0.49863 m | **-0.1%** |
| | Std Dev | **1.92456 m** | 1.92902 m | **-0.2%** |

*Reconstructed maps aligned to the ground-truth disaster environment mesh via ICP (90% overlap); note Cluster ICP has no mapping module.*

</div>

---

### Global Registration Benchmark

Because point-to-mesh matching is a local refinement step, MA-LOAM requires a reasonable initial global pose at *t* = 0. Classical feature-based global registration methods (**FGR** and **RANSAC** with FPFH descriptors) struggle under partial scan-to-model overlap, whereas **Deep Global Registration (DGR)** with FCGF features generalizes zero-shot to **Haus FZK** using pretrained KITTI weights (30 cm voxel grid), achieving **16.5 cm** translation accuracy before local Cluster ICP refinement:

<div align="center">

| Pose Component / Error | Ground Truth | DGR *(FCGF, 30 cm)* | FGR *(FPFH)* | RANSAC *(FPFH)* |
| :--- | :---: | :---: | :---: | :---: |
| *x* (m) | 6.000 | 6.061 | 5.943 | 9.047 |
| *y* (m) | 1.500 | 1.608 | 4.050 | 3.160 |
| *z* (m) | 0.588 | 0.479 | 1.473 | 3.357 |
| **Translation Error *ε*<sub>transl</sub> (m)** | — | **0.165** | 2.700 | 4.439 |
| Roll / Pitch / Yaw (°) | 0° / 0° / 0° | 1.26° / -0.95° / 0.34° | 0° / 0° / 0° | -164.95° / 11.51° / -49.06° |
| **Rotation Error *ε*<sub>rot</sub> (°)** | — | 1.61° | **0.00°** *(wrong pos.)* | 161.61° |

</div>

---

## Computational Performance

Voxel size (*l*<sub>vox</sub>) is the primary lever balancing accuracy and runtime, as it directly governs the number of extracted mesh features |*F*<sub>M</sub>| (capped at 3 per voxel in this timing benchmark; reference |*F*<sub>E</sub>| ≈ 180, |*F*<sub>S</sub>| ≈ 300). Most execution time is spent inside the Ceres non-linear solver—choosing ***l*<sub>vox</sub> = 1.0 m** achieves **~90 ms/scan (>10 Hz real-time)** on CPU alone.

<p align="center">
  <img src="docs/images/runtime_voxel_size.png" alt="Voxel Size vs Runtime and Feature Count" width="66%" />
  <br />
  <sub><b>Runtime scaling vs. voxel size:</b> Larger voxels reduce mesh feature count and total odometry runtime to real-time (&gt;10 Hz) rates.</sub>
</p>

<div align="center">

| Voxel Size (m) | ~Mesh Features (\|*F*<sub>M</sub>\|) | Mesh Feature Time | Total Odometry Time |
| :---: | :---: | :---: | :---: |
| **1.00** | 350 | 20 ms | **~90 ms** *(>10 Hz)* |
| **0.50** | 990 | 16 ms | ~120 ms |
| **0.25** *(default)* | 2,600 | 14 ms | ~190 ms |
| **0.10** | 4,700 | 13 ms | ~350 ms |

*Measured on Intel Core i7-9750H (CPU-only) running simultaneously with Gazebo simulation; standalone / pre-recorded playback achieves lower latency.*

</div>

---

## Limitations and Future Work

> [!WARNING]
> **Sensitivity to Initial Global Pose:** Because point-to-mesh optimization relies on nearest-surface correspondences, a poor initial pose estimate causes features to snap onto incorrect walls, preventing convergence (whereas scan-only A-LOAM is unaffected by global initialization). Likewise, off-the-shelf KITTI-pretrained DGR succeeded on Haus FZK but struggled on the repetitive corridors of Office EG without domain-specific retraining.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/limitation_bad_init_maloam.png" alt="MA-LOAM Failure under Bad Initial Pose" width="100%" />
      <br />
      <sub><b>MA-LOAM with poor initial pose:</b> Incorrect mesh associations pull the trajectory off course (max error 12.0 m).</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/limitation_bad_init_loam.png" alt="A-LOAM Unaffected by Bad Initial Pose" width="100%" />
      <br />
      <sub><b>A-LOAM (same scenario):</b> Independent of global prior initialization (drifts normally, max error 5.3 m).</sub>
    </td>
  </tr>
</table>

**Promising directions identified in the thesis:**
1. **Loop Closure:** Integrating pose-graph loop closure to suppress drift when only partial BIM coverage exists.
2. **Adaptive Feature Weighting:** Dynamically adjusting (*λ*<sub>M</sub>, *λ*<sub>E</sub>, *λ*<sub>S</sub>) based on local scan-to-model agreement.
3. **Feature Fitness Scoring:** Ranking mesh features by cluster size, descriptor quality, and sensor range to cap solver load while boosting accuracy.
4. **BIM Mesh Decimation:** Simplifying sub-millimeter CAD details via vertex clustering or incremental decimation before constructing the AABB tree.

---

## Installation and Building

### Prerequisites and Dependencies

- **OS / ROS:** Ubuntu 18.04 / 20.04 with ROS Melodic / Noetic (`catkin_tools` recommended)
- **C++ Libraries:** [Ceres Solver](http://ceres-solver.org/), [CGAL](https://www.cgal.org/), [PCL](https://pointclouds.org/), [OpenCV](https://opencv.org/), Eigen3
- **ROS Packages:** `gazebo_ros`, `velodyne_description`, `pcl_ros`, `pcl_conversions`, `cv_bridge`, `image_transport`, `nav_msgs`, `tf`, `tf2`, `tf2_ros`
- **Optional Tools:** [`evo`](https://github.com/MichaelGrupp/evo) (trajectory evaluation), [Open3D](http://www.open3d.org/) (`scripts/generate_env_pcl.py`), [DGR](https://github.com/chrischoy/DeepGlobalRegistration) (global pose initialization)

### Build Instructions

Clone this repository into your catkin workspace's `src/` folder, navigate into the package directory, and build in Release mode:

```bash
cd ~/catkin_ws/src
git clone https://github.com/darkscyla/MA-LOAM.git
cd MA-LOAM
catkin build --this --no-deps --cmake-args -DCMAKE_BUILD_TYPE=Release
source ~/catkin_ws/devel/setup.bash
```

For `catkin_make` users or building a single package without `catkin_tools`, see [this ROS Answers guide](https://answers.ros.org/question/54178/how-to-build-just-one-package-using-catkin_make/).

---

## Configuration

All MA-LOAM clustering, AABB-tree, and joint optimization parameters live in [`config/config.yaml`](config/config.yaml) (A-LOAM parameters are in [`config/aloam_param.yaml`](config/aloam_param.yaml)):

| Parameter | Default | Symbol | Description |
| :--- | :---: | :---: | :--- |
| `distance_threshold` | `2.0` | *d*<sub>M,th</sub> | Max point-to-mesh distance (m); points beyond this are rejected (`< 0` = infinite) |
| `nn_normals` | `10` | *n*<sub>nn</sub> | Number of nearest neighbors used for PCA surface normal estimation |
| `max_features` | `2` | *n*<sub>F<sub>M</sub></sub> | Maximum clustered mesh features retained per voxel |
| `min_elements` | `2` | *n*<sub>pt,min</sub> | Minimum points required for a cluster to be valid (noise filter) |
| `voxel_size` | `0.25` | *l*<sub>vox</sub> | Cartesian voxel grid edge length (m) |
| `merge_eps` | `0.25` | *ε*<sub>merge</sub> | Normal norm difference threshold below which 2 clusters are merged |
| `corner_weight` | `1.0` | *λ*<sub>E</sub> | Weight for LOAM edge/corner features |
| `surface_weight` | `1.0` | *λ*<sub>S</sub> | Weight for LOAM planar surface features |
| `mesh_weight` | `0.5` | *λ*<sub>M</sub> | Weight for BIM point-to-mesh features |
| `max_mesh_features` | `-1` | *n*<sub>F<sub>M</sub>,max</sub> | Global cap on mesh features (`< 0` = unlimited) |
| `parallel_solver` | `true` | — | Enable multi-threaded Ceres solver |

---

## Usage

### 1. Running with Gazebo Simulation

When a bag file contains only the robot trajectory (such as [`resources/bags/haus_fzk/haus_fzk_gt.bag`](resources/bags/haus_fzk)), run Gazebo to simulate VLP-16 LiDAR scans live:

```bash
roslaunch ma_loam haus_fzk.launch
```

For an environment named `my_env`, MA-LOAM expects the collision/reference STL mesh at:
```text
resources/environments/my_env/my_env.stl
```

To use a **different reference mesh** for point-to-mesh correspondences (e.g., an unfurnished BIM prior while Gazebo simulates the furnished world), place the alternate mesh at `resources/environments/my_env/my_env<TAG>.stl` and pass `mesh_postfix`. For example, to test `haus_fzk` against the unfurnished model [`haus_fzk_clean.stl`](resources/environments/haus_fzk/haus_fzk_clean.stl):

```bash
roslaunch ma_loam haus_fzk.launch mesh_postfix:=_clean
```

Additional launch arguments include `mapping:=true` (enable 1 Hz 3D mapping), `gazebo:=true` (open Gazebo GUI), and `gpu:=false` *(CPU raycasting is recommended due to a known Gazebo GPU Velodyne distortion bug)*.

### 2. Running with ROS Bag Files

When playing pre-recorded bag files with custom topic names—for example:

```text
topics: /robot/lidar_3d/points     X msgs    : sensor_msgs/PointCloud2
        /tf                        X msgs    : tf2_msgs/TFMessage      (N connections)
        /tf_static                 X msgs    : tf2_msgs/TFMessage
```

remap the LiDAR `PointCloud2` topic to `/velodyne_points`:

```bash
rosbag play my_bag.bag /robot/lidar_3d/points:=/velodyne_points --topics /robot/lidar_3d/points /tf /tf_static
```

**Required TF Frames:**
1. The LiDAR frame must be named `velodyne`. If your bag publishes another frame (e.g., `diff_frame`), bridge it in your launch file with a static transform:
   ```xml
   <node pkg="tf" type="static_transform_publisher" name="$(anon velodyne)" args="0 0 0 0 0 0 1 velodyne diff_frame 1" />
   ```
2. A transform between `base_footprint` and `velodyne` must be published (can be identity if your initial pose is already expressed in the LiDAR frame). See [`launch/haus_fzk_bag.launch`](launch/haus_fzk_bag.launch) and [`launch/empty_room.launch`](launch/empty_room.launch) for complete templates.

### 3. Using Your Own 3D BIM / CAD Model

1. Export the static structural geometry of your BIM/CAD model (ideally filtering out doors, windows, and glass) as an `.stl` triangle mesh.
2. Create `resources/environments/<your_env>/` following the structure of [`resources/environments/haus_fzk/`](resources/environments/haus_fzk/).
3. Create a launch file referencing `env_template.launch` (Gazebo) or `env_template_bag.launch` (bag playback) and specify `rob_pose` with the initial `[x, y, z, qx, qy, qz, qw]` estimate.

---

## Initial Pose Estimation with Deep Global Registration (DGR)

MA-LOAM requires a reasonable initial global pose in the launch file. When the starting pose is unknown, [Deep Global Registration (DGR)](https://github.com/chrischoy/DeepGlobalRegistration) can be run offline to estimate it. Because DGR requires CUDA, GPU-compiled PyTorch, and the Minkowski Engine, it is kept decoupled from the core ROS C++ build:

1. Set up the DGR environment following the [official DGR instructions](https://github.com/chrischoy/DeepGlobalRegistration).
2. Download the pretrained KITTI weights `ResUNetBN2C-feat32-kitti-v0.3.pth` from the official DGR repository.
3. Sample your environment `.stl` mesh into a `.pcd` point cloud using the included Poisson-disk sampling script [`scripts/generate_env_pcl.py`](scripts/generate_env_pcl.py):
   ```bash
   python3 scripts/generate_env_pcl.py --name haus_fzk --samples 100000 --postfix _clean
   ```
4. Run [`scripts/dgr_mod/deep_global_pose_estimation.py`](scripts/dgr_mod/deep_global_pose_estimation.py) with both the sampled environment `.pcd` and initial LiDAR scan `.pcd` to compute and visualize the initial transform. *(Updated for Open3D `0.13.0` API changes; the upstream DGR script may be used with older Open3D versions.)*

---

## Trajectory Evaluation

Trajectories are evaluated against ground truth using [`evo`](https://github.com/MichaelGrupp/evo).

**1. Record MA-LOAM's optimized pose stream (`/optimized_pose`):**

```bash
rosbag record -O traj.bag /optimized_pose /tf /tf_static
```

**2. Compute Translation and Rotation Absolute Pose Error (APE):**

```bash
# Translation APE (meters)
evo_ape bag traj.bag /tf:world.velodyne /optimized_pose -v -p --plot_mode xy --t_max_diff 0.05

# Rotation APE (degrees)
evo_ape bag traj.bag /tf:world.velodyne /optimized_pose -v -p --plot_mode xy --t_max_diff 0.05 --pose_relation angle_deg
```

**3. Export to TUM format & compare across bags (with optional Umeyama SE(3) alignment `-a`):**

```bash
evo_traj bag my_bag.bag /tf:robot_odom.robot_top_3d_laser_link --save_as_tum
mv tf_robot_odom.robot_top_3d_laser_link.tum gt_odom.tum

evo_traj bag traj.bag /optimized_pose --save_as_tum
mv optimized_pose.tum ma_loam.tum

# Compare with Umeyama alignment (-a)
evo_ape tum gt_odom.tum ma_loam.tum -av -p --plot_mode xy --t_max_diff 0.05
```

---

## Repository Structure

```text
MA-LOAM/
├── config/
│   ├── config.yaml                  # CICP, AABB-tree & joint optimization parameters
│   └── aloam_param.yaml             # Base A-LOAM scan/mapping parameters
├── docs/images/                     # Architecture diagrams, plots & benchmark visuals
├── launch/
│   ├── haus_fzk.launch              # Haus FZK Gazebo simulation launch
│   ├── haus_fzk_bag.launch          # Haus FZK rosbag playback launch
│   ├── empty_room.launch            # Office EG rosbag playback launch
│   ├── env_template*.launch         # Reusable environment templates
│   └── aloam_mod/                   # VLP-16 / HDL-32 / HDL-64 / KITTI launch files
├── resources/
│   ├── bags/haus_fzk/               # Sample ground-truth trajectory bag
│   ├── environments/                # Reference STL/PCD models & Gazebo worlds
│   └── urdf/                        # Velodyne VLP-16 xacro sensor descriptions
├── rviz/                            # Pre-configured RViz visualization profiles
├── scripts/
│   ├── generate_env_pcl.py          # Poisson-disk STL → PCD sampler for DGR
│   ├── set_model_state.py           # Initial Gazebo pose helper
│   ├── tf_sensor.py                 # Ground-truth sensor TF publisher
│   └── dgr_mod/                     # Deep Global Registration (Open3D 0.13+ compatible)
└── src/
    ├── cluster_icp.cpp              # Voxelization, PCA normals, Silhouette K-Means, CGAL AABB-tree
    ├── cluster_icp_ros.cpp          # ROS wrapper, Ceres point-to-mesh residual setup & RViz debug
    ├── main.cpp                     # Standalone Cluster ICP runner node
    ├── aloam_mod/                   # Modified A-LOAM scanRegistration, laserOdometry, laserMapping
    └── ma_loam/                     # Public C++ headers & Ceres autodiff cost functors
```

---

## Thesis and Citation

This repository is the official open-source implementation of the Master's Thesis completed at the **Technical University of Munich (TUM)**:

> **Model Aware LiDAR Odometry and Mapping (MA-LOAM): Improving Simultaneous Localization and Mapping accuracy by robustly leveraging a Building Information Model**
>
> **Author:** Muhammad Hamza Sattar (M.Sc. Computational Mechanics)
> **Chair:** Chair of Computational Modeling and Simulation (CMS), Department of Civil, Geo and Environmental Engineering, TUM
> **Supervisors:** Prof. Dr.-Ing. André Borrmann · M.Sc. Miguel Arturo Vega Torres · M.Sc. Martin Oelsch (Chair of Media Technology)
> **Date:** February 2022

If you find this work helpful in your research or projects, please consider citing:

```bibtex
@mastersthesis{sattar2022maloam,
  author  = {Muhammad Hamza Sattar},
  title   = {Model Aware LiDAR Odometry and Mapping (MA-LOAM): Improving Simultaneous Localization and Mapping accuracy by robustly leveraging a Building Information Model},
  school  = {Technical University of Munich (TUM), Chair of Computational Modeling and Simulation},
  year    = {2022},
  month   = {February},
  url     = {https://github.com/darkscyla/MA-LOAM}
}
```

---

## Acknowledgements and License

MA-LOAM builds upon and was inspired by:
- [**A-LOAM**](https://github.com/HKUST-Aerial-Robotics/A-LOAM) (HKUST Aerial Robotics) & **LOAM** (Zhang & Singh, RSS 2014)
- **R-LOAM** (Oelsch et al., IEEE RA-L 2021) — point-to-mesh integration in LOAM
- **Cluster ICP** (Tazir et al., Autonomous Robots 2018) — normal-clustered point cloud matching
- [**Deep Global Registration**](https://github.com/chrischoy/DeepGlobalRegistration) (Choy et al., CVPR 2020) — deep global point cloud registration
- [**evo**](https://github.com/MichaelGrupp/evo) (Michael Grupp) — trajectory evaluation suite

Released under the **MIT License** (see [`package.xml`](package.xml)).
