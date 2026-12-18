// SPDX-FileCopyrightText: (C) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

/** @type {import('@docusaurus/plugin-content-docs').SidebarsConfig} */
const sidebars = {
  "developmentStackSidebar": [
    {
      "type": "doc",
      "id": "ai-suite-robotics",
      "label": "Robotics AI Suite"
    },
    {
      "type": "category",
      "label": "Getting Started",
      "collapsible": true,
      "collapsed": false,
      "items": [
        {
          "type": "doc",
          "id": "platform_foundation/system_requirements",
          "label": "System Requirements"
        },
        {
          "type": "category",
          "label": "Development Kits",
          "link": {
            "type": "doc",
            "id": "platform_foundation/development_kits/index"
          },
          "items": [
            {
              "type": "category",
              "label": "AAEON CEXD-INTRBL",
              "link": {
                "type": "doc",
                "id": "platform_foundation/development_kits/robinson-bay/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "platform_foundation/development_kits/robinson-bay/bios-configuration",
                  "label": "BIOS Configuration"
                },
                {
                  "type": "doc",
                  "id": "platform_foundation/development_kits/robinson-bay/supported-operating-systems",
                  "label": "Supported Operating Systems"
                },
                {
                  "type": "category",
                  "label": "Interfaces",
                  "link": {
                    "type": "doc",
                    "id": "platform_foundation/development_kits/robinson-bay/interfaces/index"
                  },
                  "items": [
                    {
                      "type": "doc",
                      "id": "platform_foundation/development_kits/robinson-bay/interfaces/gmsl",
                      "label": "GMSL"
                    },
                    {
                      "type": "doc",
                      "id": "platform_foundation/development_kits/robinson-bay/interfaces/can",
                      "label": "CAN Bus"
                    },
                    {
                      "type": "doc",
                      "id": "platform_foundation/development_kits/robinson-bay/interfaces/gpio",
                      "label": "GPIO"
                    }
                  ]
                }
              ]
            },
            {
              "type": "category",
              "label": "AAEON UP Nexus WCL Edge",
              "link": {
                "type": "doc",
                "id": "platform_foundation/development_kits/up-nexus-wcl-edge/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "platform_foundation/development_kits/up-nexus-wcl-edge/supported-operating-systems",
                  "label": "Supported Operating Systems"
                }
              ]
            },
            {
              "type": "category",
              "label": "AAEON UP WCL Edge",
              "link": {
                "type": "doc",
                "id": "platform_foundation/development_kits/up-wcl-edge/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "platform_foundation/development_kits/up-wcl-edge/supported-operating-systems",
                  "label": "Supported Operating Systems"
                }
              ]
            },
            {
              "type": "category",
              "label": "ASUS NUC 16",
              "link": {
                "type": "doc",
                "id": "platform_foundation/development_kits/asus-nuc-16/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "platform_foundation/development_kits/asus-nuc-16/supported-operating-systems",
                  "label": "Supported Operating Systems"
                }
              ]
            },
            {
              "type": "category",
              "label": "Advantech MIO-5381",
              "link": {
                "type": "doc",
                "id": "platform_foundation/development_kits/Advantech-MIO5381/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "platform_foundation/development_kits/Advantech-MIO5381/supported-operating-systems",
                  "label": "Supported Operating Systems"
                },
                {
                  "type": "category",
                  "label": "Interfaces",
                  "link": {
                    "type": "doc",
                    "id": "platform_foundation/development_kits/Advantech-MIO5381/interfaces/index"
                  },
                  "items": [
                    {
                      "type": "doc",
                      "id": "platform_foundation/development_kits/Advantech-MIO5381/interfaces/gmsl",
                      "label": "GMSL"
                    },
                    {
                      "type": "doc",
                      "id": "platform_foundation/development_kits/Advantech-MIO5381/interfaces/can",
                      "label": "CAN Bus"
                    },
                    {
                      "type": "doc",
                      "id": "platform_foundation/development_kits/Advantech-MIO5381/interfaces/gpio",
                      "label": "GPIO"
                    }
                  ]
                }
              ]
            }
          ]
        },
        {
          "type": "category",
          "label": "Installation & Setup",
          "link": {
            "type": "doc",
            "id": "platform_foundation/getting_started"
          },
          "items": [
            {
              "type": "doc",
              "id": "platform_foundation/getting_started/express",
              "label": "Express Setup"
            },
            {
              "type": "doc",
              "id": "platform_foundation/getting_started/image_composer_tool",
              "label": "Image Composer Tool Setup"
            },
            {
              "type": "doc",
              "id": "platform_foundation/getting_started/step_by_step",
              "label": "Step by Step Setup"
            },
            {
              "type": "doc",
              "id": "platform_foundation/getting_started/conditional",
              "label": "Conditional Setup"
            }
          ]
        }
      ]
    },
    {
      "type": "category",
      "label": "Components",
      "collapsible": true,
      "collapsed": false,
      "items": [
        {
          "type": "doc",
          "id": "components/runtime/index",
          "label": "ROS 2 Runtime"
        },
        {
          "type": "category",
          "label": "Real-time Determinism",
          "link": {
            "type": "doc",
            "id": "components/realtime_determinism/index"
          },
          "items": [
            {
              "type": "doc",
              "id": "components/realtime_determinism/realtime_linux",
              "label": "Real-time Linux"
            },
            {
              "type": "doc",
              "id": "components/realtime_determinism/rt_tuning_guide",
              "label": "Real-time Tuning Guide"
            },
            {
              "type": "doc",
              "id": "components/realtime_determinism/ethercat",
              "label": "IgH EtherCAT Master Stack"
            }
          ]
        },
        {
          "type": "category",
          "label": "Sensors & Perception",
          "link": {
            "type": "doc",
            "id": "components/sensors/index"
          },
          "items": [
            {
              "type": "link",
              "label": "Verified Supported Edge Cameras",
              "href": "https://builders.intel.com/solutionslibrary/verified-supported-edge-camera"
            },
            {
              "type": "doc",
              "id": "components/sensors/cameras/gmsl/index",
              "label": "GMSL Camera Guide"
            },
            {
              "type": "category",
              "label": "USB Camera Guide",
              "link": {
                "type": "doc",
                "id": "components/sensors/cameras/usb/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "components/sensors/cameras/usb/realsense",
                  "label": "RealSense"
                }
              ]
            },
            {
              "type": "doc",
              "id": "components/sensors/lidar",
              "label": "LiDAR"
            },
            {
              "type": "doc",
              "id": "components/sensors/sensor-bridge",
              "label": "Sensor Bridge"
            },
            {
              "type": "category",
              "label": "Perception & Point Cloud",
              "link": {
                "type": "doc",
                "id": "components/sensors/reference_applications/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "components/sensors/reference_applications/realsense-ros2",
                  "label": "RealSense Camera with ROS 2"
                },
                {
                  "type": "doc",
                  "id": "components/sensors/reference_applications/pointcloud-groundfloor-segmentation",
                  "label": "3D Pointcloud Groundfloor Segmentation"
                },
                {
                  "type": "doc",
                  "id": "components/sensors/libpcl-oneapi",
                  "label": "PCL oneAPI Component"
                },
                {
                  "type": "doc",
                  "id": "components/sensors/libflann-oneapi",
                  "label": "FLANN oneAPI Component"
                },
                {
                  "type": "doc",
                  "id": "components/sensors/orb-extractor",
                  "label": "GPU ORB Extractor"
                },
                {
                  "type": "doc",
                  "id": "components/sensors/sift-extractor",
                  "label": "GPU SIFT Extractor"
                }
              ]
            }
          ]
        },
        {
          "type": "category",
          "label": "Navigation & SLAM",
          "link": {
            "type": "doc",
            "id": "components/navigation/index"
          },
          "items": [
            "components/navigation/nav2-integration",
            "components/navigation/its-path-planner-plugin",
            "components/navigation/navigation-relocalization",
            "components/navigation/dynamic-obstacle-avoidance",
            "components/navigation/lio-livo-pipelines",
            {
              "type": "doc",
              "id": "components/navigation/dlio-oneapi",
              "label": "DLIO oneAPI Component"
            },
            {
              "type": "doc",
              "id": "components/navigation/collaborative-slam",
              "label": "Collaborative Visual SLAM"
            },
            {
              "type": "doc",
              "id": "components/navigation/run-fastmapping-algorithm",
              "label": "FastMapping Algorithm"
            },
            {
              "type": "doc",
              "id": "components/navigation/adbscan-follow-me",
              "label": "ADBSCAN Follow-me"
            }
          ]
        },
        {
          "type": "doc",
          "id": "components/manipulation/index",
          "label": "Manipulation"
        },
        {
          "type": "doc",
          "id": "components/simulation/index",
          "label": "Simulation"
        },
        {
          "type": "category",
          "label": "Virtualization & Workshops",
          "link": {
            "type": "doc",
            "id": "components/virtualization/index"
          },
          "items": [
            {
              "type": "doc",
              "id": "components/virtualization/kvm_guide",
              "label": "KVM Guide"
            },
            {
              "type": "doc",
              "id": "components/virtualization/image_build",
              "label": "Image Build"
            },
            {
              "type": "doc",
              "id": "components/virtualization/kvm_config_tool_guide",
              "label": "KVM Robotics Configurator"
            },
            {
              "type": "category",
              "label": "Canonical Workshop Environments",
              "link": {
                "type": "doc",
                "id": "components/virtualization/workshops/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/getting-started",
                  "label": "Getting Started"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/how-it-works",
                  "label": "How Workshops Work"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/object-detection",
                  "label": "Object Detection"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/wandering",
                  "label": "Wandering"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/its-planner",
                  "label": "ITS Path Planner"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/fast-mapping",
                  "label": "FastMapping"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/groundfloor",
                  "label": "Groundfloor Segmentation"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/adbscan",
                  "label": "ADBSCAN"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/collaborative-slam",
                  "label": "Collaborative SLAM"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/realsense",
                  "label": "RealSense Camera"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/multicam",
                  "label": "Multi-camera AI Demo"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/benchmark-framework",
                  "label": "Robotics System Profiler"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/ros1-bridge",
                  "label": "ROS 1 Bridge"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/ros-distros",
                  "label": "ROS Distributions and Interoperability"
                },
                {
                  "type": "doc",
                  "id": "components/virtualization/workshops/troubleshooting",
                  "label": "Troubleshooting"
                }
              ]
            }
          ]
        },
        {
          "type": "category",
          "label": "Benchmarking & Profiling",
          "link": {
            "type": "doc",
            "id": "components/benchmarking/index"
          },
          "items": [
            {
              "type": "doc",
              "id": "components/benchmarking/vtune-profiler",
              "label": "VTune™ Profiler"
            },
            {
              "type": "category",
              "label": "Robotics System Profiler",
              "link": {
                "type": "doc",
                "id": "components/benchmarking/robotics-system-profiler/index"
              },
              "items": [
                "components/benchmarking/robotics-system-profiler/overview",
                "components/benchmarking/robotics-system-profiler/installation",
                "components/benchmarking/robotics-system-profiler/quick-start",
                "components/benchmarking/robotics-system-profiler/commands",
                "components/benchmarking/robotics-system-profiler/grafana",
                "components/benchmarking/robotics-system-profiler/wandering-benchmark",
                "components/benchmarking/robotics-system-profiler/picknplace-benchmark",
                "components/benchmarking/robotics-system-profiler/realsense2-tutorial-benchmark",
                "components/benchmarking/robotics-system-profiler/examples"
              ]
            }
          ]
        },
        {
          "type": "category",
          "label": "Security",
          "link": {
            "type": "doc",
            "id": "components/security/index"
          },
          "items": [
            {
              "type": "link",
              "label": "Application Security Enablement",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security.html"
            },
            {
              "type": "link",
              "label": "IFWI Flashing Guide",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/ifwi_flashing_guide.html"
            },
            {
              "type": "link",
              "label": "UEFI Secure Boot",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/enable_uefi.html"
            },
            {
              "type": "link",
              "label": "Install Ubuntu with Full Disk Encryption",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/enable_full_disk_install.html"
            },
            {
              "type": "link",
              "label": "Total Memory Encryption (TME)",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/enable_tme.html"
            },
            {
              "type": "link",
              "label": "Trusted Compute Overview",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/trusted_compute_introduction.html"
            },
            {
              "type": "link",
              "label": "Trusted Compute Smart Intersection",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/trusted_compute_si.html"
            },
            {
              "type": "link",
              "label": "Trusted Compute Smart Intersection Agent",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/trusted_compute_si_agent.html"
            },
            {
              "type": "link",
              "label": "Intel HW Key Generation & Cryptography with OpenSSL",
              "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/application-security/hw_key_gen_crypto.html"
            }
          ]
        }
      ]
    },
    {
      "type": "category",
      "label": "AI Toolkits",
      "collapsible": true,
      "collapsed": false,
      "items": [
        {
          "type": "doc",
          "id": "ai_resources/intel_powered_ai",
          "label": "Overview"
        },
        {
          "type": "category",
          "label": "OpenVINO™",
          "link": {
            "type": "doc",
            "id": "ai_resources/openvino/index"
          },
          "items": [
            {
              "type": "category",
              "label": "Software Solutions",
              "link": {
                "type": "doc",
                "id": "ai_resources/openvino/reference_applications/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "ai_resources/openvino/reference_applications/segmentation_realsense_tutorial",
                  "label": "Semantic Segmentation with RealSense"
                },
                {
                  "type": "doc",
                  "id": "ai_resources/openvino/reference_applications/object_detection_tutorial",
                  "label": "Object Detection"
                },
                {
                  "type": "doc",
                  "id": "ai_resources/openvino/reference_applications/openvino_multicam_demo",
                  "label": "OpenVINO™ Multi-Camera Demo"
                },
                {
                  "type": "doc",
                  "id": "ai_resources/openvino/reference_applications/yolov8_openvino_tutorial",
                  "label": "YOLOv8 with OpenVINO™"
                },
                {
                  "type": "doc",
                  "id": "ai_resources/openvino/reference_applications/yolo26_openvino_tutorial",
                  "label": "YOLO26 with OpenVINO™"
                }
              ]
            },
            {
              "type": "category",
              "label": "OpenVINO™ Supported Models",
              "link": {
                "type": "doc",
                "id": "ai_resources/openvino/models/index"
              },
              "items": [
                "ai_resources/openvino/models/model_act",
                "ai_resources/openvino/models/model_cns",
                "ai_resources/openvino/models/model_dp",
                "ai_resources/openvino/models/model_idp3",
                "ai_resources/openvino/models/model_superpoint",
                "ai_resources/openvino/models/model_lightglue",
                "ai_resources/openvino/models/model_fastbev",
                "ai_resources/openvino/models/model_depthanythingv2",
                "ai_resources/openvino/models/model_rdt",
                "ai_resources/openvino/models/model_gr00t_n1d7"
              ]
            },
            "ai_resources/openvino/pi05-optimization",
            {
              "type": "doc",
              "id": "ai_resources/openvino/openvino_physical_ai_runtime",
              "label": "OpenVINO™ Physical AI"
            }
          ]
        },
        {
          "type": "doc",
          "id": "ai_resources/developer_tools/pytorch-xpu",
          "label": "PyTorch XPU"
        },
        {
          "type": "doc",
          "id": "ai_resources/physical_ai_studio",
          "label": "Physical AI Studio"
        },
        {
          "type": "doc",
          "id": "ai_resources/developer_tools/geti",
          "label": "Geti™"
        },
        {
          "type": "doc",
          "id": "ai_resources/developer_tools/oneapi",
          "label": "Intel® oneAPI"
        },
        {
          "type": "doc",
          "id": "ai_resources/skills/index",
          "label": "AI Skills"
        }
      ]
    },
    {
      "type": "category",
      "label": "Reference Workflows",
      "collapsible": true,
      "collapsed": false,
      "items": [
        {
          "type": "category",
          "label": "Autonomous Mobile Robot",
          "link": {
            "type": "doc",
            "id": "software_references/amr/index"
          },
          "items": [
            {
              "type": "category",
              "label": "Simulation References",
              "link": {
                "type": "doc",
                "id": "software_references/amr/simulation/index"
              },
              "items": [
                "software_references/amr/simulation/basic_sim",
                "software_references/amr/simulation/wandering_sim"
              ]
            },
            {
              "type": "category",
              "label": "Deployment References",
              "link": {
                "type": "doc",
                "id": "software_references/amr/deployment/index"
              },
              "items": [
                "software_references/amr/deployment/teleop_deploy",
                "software_references/amr/deployment/wandering_deploy"
              ]
            }
          ]
        },
        {
          "type": "category",
          "label": "Humanoid Robot",
          "link": {
            "type": "doc",
            "id": "software_references/humanoid/index"
          },
          "items": [
            {
              "type": "doc",
              "id": "software_references/humanoid/packages_list",
              "label": "Humanoid Packages"
            },
            {
              "type": "category",
              "label": "Software Tutorials",
              "link": {
                "type": "doc",
                "id": "software_references/humanoid/sample_pipelines"
              },
              "items": [
                "software_references/humanoid/sample_pipelines/imitation_learning_act",
                "software_references/humanoid/sample_pipelines/mpc_demo",
                "software_references/humanoid/sample_pipelines/diffusion_policy",
                "software_references/humanoid/sample_pipelines/ORB_VSLAM",
                "software_references/humanoid/sample_pipelines/point_lio_demo",
                "software_references/humanoid/sample_pipelines/llm_robotics",
                "software_references/humanoid/sample_pipelines/robotics_diffusion_transformer",
                "software_references/humanoid/sample_pipelines/pi05_with_rtc",
                "software_references/humanoid/sample_pipelines/openclaw_agenticros_demo",
                "software_references/humanoid/sample_pipelines/fast_livo2_demo",
                "software_references/humanoid/sample_pipelines/fast_lio2_demo",
                "software_references/humanoid/sample_pipelines/gr00t_wbc",
                "software_references/humanoid/sample_pipelines/gdrnpp"
              ]
            }
          ]
        },
        {
          "type": "category",
          "label": "Stationary Arm",
          "link": {
            "type": "doc",
            "id": "software_references/stationary_arm/index"
          },
          "items": [
            {
              "type": "category",
              "label": "Robotics Performance Primitives (RPP)",
              "link": {
                "type": "doc",
                "id": "software_references/stationary_arm/rpp/index"
              },
              "items": [
                {
                  "type": "doc",
                  "id": "software_references/stationary_arm/rpp/simulation",
                  "label": "Simulation Reference"
                },
                {
                  "type": "doc",
                  "id": "software_references/stationary_arm/rpp/deployment",
                  "label": "Physical Hardware Deployment"
                }
              ]
            },
            {
              "type": "doc",
              "id": "software_references/stationary_arm/simulation/rvc_sim",
              "label": "Vision and Controls Simulation Reference"
            },
            {
              "type": "doc",
              "id": "software_references/stationary_arm/deployment/rvc_deploy",
              "label": "Vision and Controls Deployment Reference"
            },
            {
              "type": "doc",
              "id": "software_references/stationary_arm/simulation/picknplace",
              "label": "Warehouse Simulation"
            }
          ]
        }
      ]
    },
    {
      "type": "category",
      "label": "Resources",
      "collapsible": true,
      "collapsed": false,
      "items": [
        {
          "type": "doc",
          "id": "resources/index",
          "label": "Software Index"
        },
        {
          "type": "doc",
          "id": "resources/heterogeneous_computing",
          "label": "Heterogeneous Computing"
        },
        {
          "type": "doc",
          "id": "resources/troubleshooting",
          "label": "Troubleshooting"
        },
        {
          "type": "doc",
          "id": "resources/glossary",
          "label": "Glossary"
        },
        {
          "type": "category",
          "label": "Release Notes",
          "link": {
            "type": "doc",
            "id": "resources/release-notes"
          },
          "items": [
            {
              "type": "doc",
              "id": "resources/release-notes/release-2026.2",
              "label": "Release Notes 2026.2"
            },
            {
              "type": "doc",
              "id": "resources/release-notes/release-2026.1",
              "label": "Release Notes 2026.1"
            },
            {
              "type": "doc",
              "id": "resources/release-notes/release-2026.0",
              "label": "Release Notes 2026.0"
            },
            {
              "type": "doc",
              "id": "resources/release-notes/release-25.36",
              "label": "Release Notes 25.36"
            },
            {
              "type": "doc",
              "id": "resources/release-notes/release-25.15",
              "label": "Release Notes 25.15"
            }
          ]
        },
        {
          "type": "link",
          "label": "Get Help or Contribute",
          "href": "https://docs.openedgeplatform.intel.com/dev/OEP-articles/contribution-guide.html"
        }
      ]
    }
  ],
  "blueprintsSidebar": [
    {
      "type": "category",
      "label": "Hardware Blueprints",
      "collapsible": false,
      "items": [
        {
          "type": "doc",
          "id": "hardware_blueprints/index",
          "label": "Blueprints and Requirements"
        },
        {
          "type": "category",
          "label": "Autonomous Mobile Robot",
          "link": {
            "type": "doc",
            "id": "hardware_blueprints/amr/index"
          },
          "items": [
            "hardware_blueprints/amr/clearpath-jackal"
          ]
        },
        {
          "type": "doc",
          "id": "hardware_blueprints/humanoid/index",
          "label": "Humanoid Robot"
        },
        {
          "type": "category",
          "label": "Stationary Arm",
          "link": {
            "type": "doc",
            "id": "hardware_blueprints/stationary_arm/index"
          },
          "items": [
            "hardware_blueprints/stationary_arm/ur5e-robotiq-realsense"
          ]
        }
      ]
    }
  ]
};

module.exports = sidebars;
