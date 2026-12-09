use thiserror::Error;

/// Typed errors produced by `freecad_rs-core`.
#[derive(Debug, Error, Clone, PartialEq)]
pub enum CadError {
    #[error("invalid parameter `{name}`: {reason}")]
    InvalidParameter { name: String, reason: String },

    #[error("invalid geometry: {0}")]
    InvalidGeometry(String),

    #[error("sketch entity not found: {0}")]
    SketchEntityNotFound(String),

    #[error(
        "sketch solver failed to converge after {iterations} iterations (residual={residual:.3e})"
    )]
    SketchDidNotConverge { iterations: usize, residual: f64 },

    #[error("sketch solver encountered singular or ill-conditioned system: {0}")]
    SketchSingular(String),

    #[error("invalid profile polygon: {0}")]
    InvalidProfile(String),

    #[error("CSG boolean operation failed: {0}")]
    CsgError(String),

    #[error("DAG cycle detected involving nodes: {0:?}")]
    CycleDetected(Vec<String>),

    #[error("DAG node not found: {0}")]
    NodeNotFound(String),

    #[error("DAG node `{node}` expected {expected}, found {actual}")]
    NodeTypeMismatch {
        node: String,
        expected: String,
        actual: String,
    },

    #[error("expression error in `{expr}`: {reason}")]
    ExpressionError { expr: String, reason: String },

    #[error("unknown parameter `{0}`")]
    UnknownParameter(String),

    #[error("mesh I/O error: {0}")]
    IoError(String),

    #[error("STEP exchange error: {0}")]
    StepError(String),

    #[error("FCStd archive error: {0}")]
    FcstdError(String),
}

pub type CadResult<T> = Result<T, CadError>;
