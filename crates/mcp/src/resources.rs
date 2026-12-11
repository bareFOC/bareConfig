//! Read-only MCP Resources (`bareconfig://*`) exposing live `WorkbenchSession` state.

use bareconfig_core::services::WorkbenchSession;
use serde_json::json;

use crate::protocol::{McpResource, ResourceContents};

pub fn list_resources() -> Vec<McpResource> {
    vec![
        McpResource {
            uri: "bareconfig://status".to_string(),
            name: "Workbench Session Status".to_string(),
            description: "Connection state, active board/node, motor & joint counts, safety guardrails, and recent logs.".to_string(),
            mime_type: "application/json".to_string(),
        },
        McpResource {
            uri: "bareconfig://telemetry".to_string(),
            name: "Live Telemetry Snapshot".to_string(),
            description: "Latest position, velocity, current, FOC Iq/Id, bus voltage, temperatures, and recent ring samples.".to_string(),
            mime_type: "application/json".to_string(),
        },
        McpResource {
            uri: "bareconfig://motors".to_string(),
            name: "Logical Motor Bank & Sensors".to_string(),
            description: "Configured logical motors, wiring ports, remaining driver pool capacity, and sensor ports.".to_string(),
            mime_type: "application/json".to_string(),
        },
        McpResource {
            uri: "bareconfig://joints".to_string(),
            name: "Joints & Kinematics".to_string(),
            description: "Configured single and coupled joints, gear ratios, soft limits, and homing state.".to_string(),
            mime_type: "application/json".to_string(),
        },
        McpResource {
            uri: "bareconfig://health".to_string(),
            name: "Board Health & Faults".to_string(),
            description: "Active hardware faults, fault history FIFO, thermal & power telemetry, RTOS load, and hardware safety limits.".to_string(),
            mime_type: "application/json".to_string(),
        },
        McpResource {
            uri: "bareconfig://safety".to_string(),
            name: "Safety Guardrails & Audit Log".to_string(),
            description: "Active voltage/current/velocity envelopes, immutable startup ceilings, lease countdown, E-STOP latch, and audit trail.".to_string(),
            mime_type: "application/json".to_string(),
        },
        McpResource {
            uri: "bareconfig://cfg".to_string(),
            name: "Active Board Configuration (.cfg)".to_string(),
            description: "Raw text of the currently loaded barefoc.cfg board definition.".to_string(),
            mime_type: "text/plain".to_string(),
        },
    ]
}

pub fn read_resource(session: &WorkbenchSession, uri: &str) -> Result<ResourceContents, String> {
    match uri {
        "bareconfig://status" => {
            let text = serde_json::to_string_pretty(&session.status_snapshot())
                .map_err(|e| e.to_string())?;
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "application/json".to_string(),
                text,
            })
        }
        "bareconfig://telemetry" => {
            let payload = json!({
                "latest": session.latest_telemetry(),
                "recent": session.sample_telemetry(32),
            });
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "application/json".to_string(),
                text: serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?,
            })
        }
        "bareconfig://motors" => {
            let text = serde_json::to_string_pretty(&session.motor_bank_snapshot())
                .map_err(|e| e.to_string())?;
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "application/json".to_string(),
                text,
            })
        }
        "bareconfig://joints" => {
            let text = serde_json::to_string_pretty(&session.list_joints())
                .map_err(|e| e.to_string())?;
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "application/json".to_string(),
                text,
            })
        }
        "bareconfig://health" => {
            let text = serde_json::to_string_pretty(&session.board_health(None))
                .map_err(|e| e.to_string())?;
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "application/json".to_string(),
                text,
            })
        }
        "bareconfig://safety" => {
            let payload = json!({
                "status": session.safety_status(),
                "recent_audit": session.recent_audit(50),
            });
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "application/json".to_string(),
                text: serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?,
            })
        }
        "bareconfig://cfg" => {
            let (_, cfg_text) = session
                .active_cfg_text()
                .ok_or_else(|| "No active board .cfg loaded".to_string())?;
            Ok(ResourceContents {
                uri: uri.to_string(),
                mime_type: "text/plain".to_string(),
                text: cfg_text,
            })
        }
        other => Err(format!("Unknown resource URI '{other}'")),
    }
}
