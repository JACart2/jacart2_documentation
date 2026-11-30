# jacart2_documentation
Central documentation hub for the JACart2 autonomous system architecture, setup guides, and service workflows.

## Repository Index

Each subsystem maintains its own setup instructions, configuration specs, and usage documentation in its respective repository:

| Repository | Description | Documentation |
| :--- | :--- | :--- |
| **`ai_navigation`** | Autonomous path planning, localization, and navigation stack. | [ai_navigation README](https://github.com/JACart2/ai_navigation/blob/main/README.md) |
| **`anomaly_detection`** | ROS2 LLM-based anomaly detection, bag recording UI, and offline evaluation pipeline. | [anomaly_detection README](https://github.com/JACart2/anomamly_detection/blob/main/README.md) |
| **`ui`** | On-cart user interface and operator controls. | [ui README](https://github.com/JACart2/ui/blob/main/README.md) |
| **`dashboard`** | System telemetry, fleet monitoring, and web dashboard services. | [dashboard README](https://github.com/JACart2/dashboard/blob/main/README.md) |
| **`docker_files`** | Dockerfiles, container configurations, and development launch scripts (e.g., `dev-run-anomaly-detection.sh`). | [docker_files README](https://github.com/JACart2/docker_files/blob/main/README.md) |

## Quick Links & Key Guides

* **Container & Environment Setup:** Start with the [`docker_files` README](https://github.com/JACart2/docker_files/blob/main/README.md) to build service images and launch development containers.
* **Anomaly Detection Annotation & Evaluation:**
  * [Annotation User Guide](https://github.com/JACart2/anomaly_detection/blob/main/system_evaluation/ANNOTATION_USER_GUIDE.md)
  * [Offline Evaluator Instruction Manual](https://github.com/JACart2/anomaly_detection/blob/main/system_evaluation/OFFLINE_EVALUATOR_MANUAL.md)

## System Architecture

```text
[ Sensors / ROS2 Topics ] ──► [ ai_navigation ] ──► [ Cart Control ]
          │
          ▼
[ anomaly_detection ] ──────► [ dashboard / ui ]
          │
  (Orchestrated via docker_files)
