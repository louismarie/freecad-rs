use crate::csg::{csg_common, csg_cut, csg_union};
use crate::error::{CadError, CadResult};
use crate::features::{
    chamfer_mesh, fillet_mesh, hole_mesh, loft_sections, polar_pattern, shell_mesh,
    sweep_profile_along_nurbs, sweep_profile_along_points, EdgeSelector, HoleHead, HoleSpec,
    SweepFrameMode,
};
use crate::math::{Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::nurbs::NurbsCurve;
use crate::primitives::{
    linear_pattern, make_cone, make_sphere, make_torus, mirror_mesh, pad_polygon, revolve_profile,
    rotate_mesh, scale_mesh, translate_mesh, try_make_box, try_make_cylinder, RevolveAxis,
};
use crate::sketch::{Sketch2D, SolvedSketch};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{E, PI, TAU};

fn default_segments() -> usize {
    32
}

fn default_v_segments() -> usize {
    16
}

fn default_fillet_segments() -> usize {
    8
}

fn default_angle() -> ExprValue {
    ExprValue::Number(360.0)
}

fn default_origin() -> [ExprValue; 3] {
    [
        ExprValue::Number(0.0),
        ExprValue::Number(0.0),
        ExprValue::Number(0.0),
    ]
}

fn default_true() -> bool {
    true
}

fn default_down_dir() -> [ExprValue; 3] {
    [
        ExprValue::Number(0.0),
        ExprValue::Number(0.0),
        ExprValue::Number(-1.0),
    ]
}

/// Cross-section definition for a `FeatureOp::Loft` operation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LoftSectionSpec {
    #[serde(default)]
    pub sketch: Option<String>,
    #[serde(default)]
    pub profile: Option<Vec<[ExprValue; 2]>>,
    pub z: ExprValue,
}

/// Numeric value or arithmetic expression referencing document parameters.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum ExprValue {
    Number(f64),
    Expr(String),
}

impl From<f64> for ExprValue {
    fn from(v: f64) -> Self {
        Self::Number(v)
    }
}

impl From<&str> for ExprValue {
    fn from(s: &str) -> Self {
        Self::Expr(s.to_string())
    }
}

impl ExprValue {
    /// Evaluate this value against a resolved parameter map.
    pub fn eval(&self, params: &BTreeMap<String, f64>) -> CadResult<f64> {
        match self {
            ExprValue::Number(v) => {
                if v.is_finite() {
                    Ok(*v)
                } else {
                    Err(CadError::ExpressionError {
                        expr: v.to_string(),
                        reason: "non-finite number".to_string(),
                    })
                }
            }
            ExprValue::Expr(s) => eval_expression(s, params),
        }
    }

    /// Collect all parameter identifiers referenced by this expression.
    pub fn referenced_params(&self) -> BTreeSet<String> {
        match self {
            ExprValue::Number(_) => BTreeSet::new(),
            ExprValue::Expr(s) => collect_expr_identifiers(s),
        }
    }
}

/// Recursive-descent arithmetic expression evaluator.
pub fn eval_expression(expr: &str, params: &BTreeMap<String, f64>) -> CadResult<f64> {
    let tokens = tokenize_expr(expr)?;
    let mut parser = ExprParser {
        expr,
        tokens: &tokens,
        pos: 0,
        params,
    };
    let val = parser.parse_expr()?;
    if parser.pos < parser.tokens.len() {
        return Err(CadError::ExpressionError {
            expr: expr.to_string(),
            reason: "unexpected trailing tokens".to_string(),
        });
    }
    if !val.is_finite() {
        return Err(CadError::ExpressionError {
            expr: expr.to_string(),
            reason: "expression evaluated to non-finite value".to_string(),
        });
    }
    Ok(val)
}

/// Extract parameter identifiers (excluding built-in constants and functions) from an expression.
pub fn collect_expr_identifiers(expr: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let Ok(tokens) = tokenize_expr(expr) else {
        return out;
    };
    for (i, tok) in tokens.iter().enumerate() {
        if let Token::Ident(name) = tok {
            let is_call = matches!(tokens.get(i + 1), Some(Token::LParen));
            if is_call {
                continue;
            }
            let lower = name.to_ascii_lowercase();
            if matches!(lower.as_str(), "pi" | "e" | "tau") {
                continue;
            }
            out.insert(name.clone());
        }
    }
    out
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Num(f64),
    Ident(String),
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    LParen,
    RParen,
    Comma,
}

fn tokenize_expr(expr: &str) -> CadResult<Vec<Token>> {
    let chars: Vec<char> = expr.chars().collect();
    let mut tokens = Vec::new();
    let mut i = 0usize;

    while let Some(&ch) = chars.get(i) {
        if ch.is_whitespace() {
            i += 1;
            continue;
        }
        match ch {
            '+' => {
                tokens.push(Token::Plus);
                i += 1;
            }
            '-' => {
                tokens.push(Token::Minus);
                i += 1;
            }
            '*' => {
                tokens.push(Token::Star);
                i += 1;
            }
            '/' => {
                tokens.push(Token::Slash);
                i += 1;
            }
            '^' => {
                tokens.push(Token::Caret);
                i += 1;
            }
            '(' => {
                tokens.push(Token::LParen);
                i += 1;
            }
            ')' => {
                tokens.push(Token::RParen);
                i += 1;
            }
            ',' => {
                tokens.push(Token::Comma);
                i += 1;
            }
            c if c.is_ascii_digit() || c == '.' => {
                let start = i;
                while let Some(&d) = chars.get(i) {
                    if d.is_ascii_digit() || d == '.' {
                        i += 1;
                    } else if (d == 'e' || d == 'E') && i > start {
                        i += 1;
                        if let Some(&sign) = chars.get(i) {
                            if sign == '+' || sign == '-' {
                                i += 1;
                            }
                        }
                    } else {
                        break;
                    }
                }
                let slice: String = chars.get(start..i).unwrap_or(&[]).iter().collect();
                let num: f64 = slice.parse().map_err(|_| CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!("invalid number literal `{slice}`"),
                })?;
                tokens.push(Token::Num(num));
            }
            c if c.is_ascii_alphabetic() || c == '_' => {
                let start = i;
                while let Some(&d) = chars.get(i) {
                    if d.is_ascii_alphanumeric() || d == '_' {
                        i += 1;
                    } else {
                        break;
                    }
                }
                let ident: String = chars.get(start..i).unwrap_or(&[]).iter().collect();
                tokens.push(Token::Ident(ident));
            }
            other => {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!("unexpected character `{other}`"),
                });
            }
        }
    }

    Ok(tokens)
}

struct ExprParser<'a> {
    expr: &'a str,
    tokens: &'a [Token],
    pos: usize,
    params: &'a BTreeMap<String, f64>,
}

impl<'a> ExprParser<'a> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.pos)
    }

    fn parse_expr(&mut self) -> CadResult<f64> {
        let mut lhs = self.parse_term()?;
        while let Some(tok) = self.peek() {
            match tok {
                Token::Plus => {
                    self.pos += 1;
                    lhs += self.parse_term()?;
                }
                Token::Minus => {
                    self.pos += 1;
                    lhs -= self.parse_term()?;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_term(&mut self) -> CadResult<f64> {
        let mut lhs = self.parse_power()?;
        while let Some(tok) = self.peek() {
            match tok {
                Token::Star => {
                    self.pos += 1;
                    lhs *= self.parse_power()?;
                }
                Token::Slash => {
                    self.pos += 1;
                    let rhs = self.parse_power()?;
                    if rhs.abs() <= 1e-15 {
                        return Err(CadError::ExpressionError {
                            expr: self.expr.to_string(),
                            reason: "division by zero".to_string(),
                        });
                    }
                    lhs /= rhs;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_power(&mut self) -> CadResult<f64> {
        let base = self.parse_unary()?;
        if matches!(self.peek(), Some(Token::Caret)) {
            self.pos += 1;
            let exp = self.parse_power()?;
            Ok(base.powf(exp))
        } else {
            Ok(base)
        }
    }

    fn parse_unary(&mut self) -> CadResult<f64> {
        match self.peek() {
            Some(Token::Plus) => {
                self.pos += 1;
                self.parse_unary()
            }
            Some(Token::Minus) => {
                self.pos += 1;
                Ok(-self.parse_unary()?)
            }
            _ => self.parse_primary(),
        }
    }

    fn parse_primary(&mut self) -> CadResult<f64> {
        match self.peek().cloned() {
            Some(Token::Num(v)) => {
                self.pos += 1;
                Ok(v)
            }
            Some(Token::LParen) => {
                self.pos += 1;
                let v = self.parse_expr()?;
                if !matches!(self.peek(), Some(Token::RParen)) {
                    return Err(CadError::ExpressionError {
                        expr: self.expr.to_string(),
                        reason: "missing closing `)`".to_string(),
                    });
                }
                self.pos += 1;
                Ok(v)
            }
            Some(Token::Ident(name)) => {
                self.pos += 1;
                if matches!(self.peek(), Some(Token::LParen)) {
                    self.pos += 1;
                    let mut args = Vec::new();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        loop {
                            args.push(self.parse_expr()?);
                            if matches!(self.peek(), Some(Token::Comma)) {
                                self.pos += 1;
                            } else {
                                break;
                            }
                        }
                    }
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        return Err(CadError::ExpressionError {
                            expr: self.expr.to_string(),
                            reason: format!("missing `)` after function `{name}`"),
                        });
                    }
                    self.pos += 1;
                    eval_builtin_fn(self.expr, &name, &args)
                } else {
                    match name.to_ascii_lowercase().as_str() {
                        "pi" => Ok(PI),
                        "e" => Ok(E),
                        "tau" => Ok(TAU),
                        _ => self
                            .params
                            .get(&name)
                            .copied()
                            .ok_or(CadError::UnknownParameter(name)),
                    }
                }
            }
            _ => Err(CadError::ExpressionError {
                expr: self.expr.to_string(),
                reason: "unexpected end of expression or invalid token".to_string(),
            }),
        }
    }
}

fn eval_builtin_fn(expr: &str, name: &str, args: &[f64]) -> CadResult<f64> {
    let require_arity = |expected: usize| -> CadResult<()> {
        if args.len() != expected {
            return Err(CadError::ExpressionError {
                expr: expr.to_string(),
                reason: format!(
                    "function `{name}` expects {expected} argument(s), got {}",
                    args.len()
                ),
            });
        }
        Ok(())
    };

    match name.to_ascii_lowercase().as_str() {
        "sin" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).sin())
        }
        "cos" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).cos())
        }
        "tan" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).tan())
        }
        "sqrt" => {
            require_arity(1)?;
            let a = args.first().copied().unwrap_or(0.0);
            if a < 0.0 {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: "sqrt of negative value".to_string(),
                });
            }
            Ok(a.sqrt())
        }
        "abs" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).abs())
        }
        "min" => {
            require_arity(2)?;
            let a = args.first().copied().unwrap_or(0.0);
            let b = args.get(1).copied().unwrap_or(0.0);
            Ok(a.min(b))
        }
        "max" => {
            require_arity(2)?;
            let a = args.first().copied().unwrap_or(0.0);
            let b = args.get(1).copied().unwrap_or(0.0);
            Ok(a.max(b))
        }
        _ => Err(CadError::ExpressionError {
            expr: expr.to_string(),
            reason: format!("unknown function `{name}`"),
        }),
    }
}

/// Parametric feature operations supported by the Document DAG.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum FeatureOp {
    Sketch {
        sketch: Sketch2D,
    },
    Box {
        sx: ExprValue,
        sy: ExprValue,
        sz: ExprValue,
        #[serde(default)]
        center: bool,
    },
    Cylinder {
        radius: ExprValue,
        height: ExprValue,
        #[serde(default = "default_segments")]
        segments: usize,
    },
    Sphere {
        radius: ExprValue,
        #[serde(default = "default_segments")]
        u_segments: usize,
        #[serde(default = "default_v_segments")]
        v_segments: usize,
    },
    Cone {
        r_bottom: ExprValue,
        r_top: ExprValue,
        height: ExprValue,
        #[serde(default = "default_segments")]
        segments: usize,
    },
    Torus {
        major_r: ExprValue,
        minor_r: ExprValue,
        #[serde(default = "default_segments")]
        major_segments: usize,
        #[serde(default = "default_v_segments")]
        minor_segments: usize,
    },
    Pad {
        #[serde(default)]
        sketch: Option<String>,
        #[serde(default)]
        profile: Option<Vec<[ExprValue; 2]>>,
        height: ExprValue,
        #[serde(default)]
        symmetric: bool,
    },
    Revolve {
        #[serde(default)]
        sketch: Option<String>,
        #[serde(default)]
        profile: Option<Vec<[ExprValue; 2]>>,
        #[serde(default)]
        axis: RevolveAxis,
        #[serde(default = "default_angle")]
        angle_deg: ExprValue,
        #[serde(default = "default_segments")]
        segments: usize,
    },
    Translate {
        input: String,
        dx: ExprValue,
        dy: ExprValue,
        dz: ExprValue,
    },
    Rotate {
        input: String,
        axis: [ExprValue; 3],
        angle_deg: ExprValue,
    },
    Scale {
        input: String,
        sx: ExprValue,
        sy: ExprValue,
        sz: ExprValue,
    },
    Mirror {
        input: String,
        plane_point: [ExprValue; 3],
        plane_normal: [ExprValue; 3],
    },
    LinearPattern {
        input: String,
        direction: [ExprValue; 3],
        spacing: ExprValue,
        count: usize,
        #[serde(default)]
        fuse: bool,
    },
    BooleanUnion {
        left: String,
        right: String,
    },
    BooleanCut {
        base: String,
        tool: String,
    },
    BooleanCommon {
        left: String,
        right: String,
    },
    Chamfer {
        input: String,
        distance: ExprValue,
        #[serde(default)]
        edges: EdgeSelector,
    },
    Fillet {
        input: String,
        radius: ExprValue,
        #[serde(default = "default_fillet_segments")]
        segments: usize,
        #[serde(default)]
        edges: EdgeSelector,
    },
    Loft {
        sections: Vec<LoftSectionSpec>,
    },
    PolarPattern {
        input: String,
        #[serde(default = "default_origin")]
        axis_origin: [ExprValue; 3],
        axis_dir: [ExprValue; 3],
        count: usize,
        #[serde(default = "default_angle")]
        total_angle_deg: ExprValue,
        #[serde(default)]
        fuse: bool,
    },
    Shell {
        input: String,
        thickness: ExprValue,
        #[serde(default = "default_true")]
        open_top: bool,
    },
    Sweep {
        #[serde(default)]
        sketch: Option<String>,
        #[serde(default)]
        profile: Option<Vec<[ExprValue; 2]>>,
        #[serde(default)]
        spine: Option<Vec<[ExprValue; 3]>>,
        #[serde(default)]
        nurbs_spine: Option<NurbsCurve>,
        #[serde(default = "default_segments")]
        spine_segments: usize,
        #[serde(default)]
        closed: bool,
        #[serde(default)]
        frame_mode: SweepFrameMode,
    },
    Hole {
        input: String,
        origin: [ExprValue; 3],
        #[serde(default = "default_down_dir")]
        direction: [ExprValue; 3],
        radius: ExprValue,
        #[serde(default)]
        depth: Option<ExprValue>,
        #[serde(default)]
        head: HoleHead,
        #[serde(default = "default_segments")]
        segments: usize,
    },
    Compound {
        inputs: Vec<String>,
    },
}

impl FeatureOp {
    /// Coarse compute weight used by `recompute_parallel` to avoid spawning OS threads
    /// for trivial waves (e.g. pure boxes or translations).
    pub fn estimated_cost(&self) -> usize {
        match self {
            FeatureOp::Box { .. }
            | FeatureOp::Translate { .. }
            | FeatureOp::Scale { .. }
            | FeatureOp::Mirror { .. }
            | FeatureOp::Compound { .. } => 1,
            FeatureOp::Rotate { .. }
            | FeatureOp::Chamfer { .. }
            | FeatureOp::Shell { .. }
            | FeatureOp::Loft { .. } => 5,
            FeatureOp::Cylinder { .. }
            | FeatureOp::Cone { .. }
            | FeatureOp::Pad { .. }
            | FeatureOp::Revolve { .. }
            | FeatureOp::Sketch { .. } => 15,
            FeatureOp::Sphere { .. }
            | FeatureOp::Torus { .. }
            | FeatureOp::Fillet { .. }
            | FeatureOp::Sweep { .. }
            | FeatureOp::LinearPattern { .. }
            | FeatureOp::PolarPattern { .. } => 40,
            FeatureOp::BooleanUnion { .. }
            | FeatureOp::BooleanCut { .. }
            | FeatureOp::BooleanCommon { .. }
            | FeatureOp::Hole { .. } => 100,
        }
    }

    /// Upstream feature node IDs this feature depends on.
    pub fn node_dependencies(&self) -> Vec<String> {
        let mut deps = Vec::new();
        match self {
            FeatureOp::Sketch { .. }
            | FeatureOp::Box { .. }
            | FeatureOp::Cylinder { .. }
            | FeatureOp::Sphere { .. }
            | FeatureOp::Cone { .. }
            | FeatureOp::Torus { .. } => {}
            FeatureOp::Pad { sketch, .. }
            | FeatureOp::Revolve { sketch, .. }
            | FeatureOp::Sweep { sketch, .. } => {
                if let Some(s) = sketch {
                    deps.push(s.clone());
                }
            }
            FeatureOp::Translate { input, .. }
            | FeatureOp::Rotate { input, .. }
            | FeatureOp::Scale { input, .. }
            | FeatureOp::Mirror { input, .. }
            | FeatureOp::LinearPattern { input, .. }
            | FeatureOp::Chamfer { input, .. }
            | FeatureOp::Fillet { input, .. }
            | FeatureOp::PolarPattern { input, .. }
            | FeatureOp::Shell { input, .. }
            | FeatureOp::Hole { input, .. } => {
                deps.push(input.clone());
            }
            FeatureOp::Loft { sections } => {
                for sec in sections {
                    if let Some(s) = &sec.sketch {
                        deps.push(s.clone());
                    }
                }
            }
            FeatureOp::Compound { inputs } => {
                deps.extend(inputs.iter().cloned());
            }
            FeatureOp::BooleanUnion { left, right } | FeatureOp::BooleanCommon { left, right } => {
                deps.push(left.clone());
                deps.push(right.clone());
            }
            FeatureOp::BooleanCut { base, tool } => {
                deps.push(base.clone());
                deps.push(tool.clone());
            }
        }
        deps
    }

    /// Parameter names directly referenced by this feature's expressions.
    pub fn referenced_params(&self) -> BTreeSet<String> {
        let mut refs = BTreeSet::new();
        let mut add = |e: &ExprValue| refs.extend(e.referenced_params());
        match self {
            FeatureOp::Sketch { .. }
            | FeatureOp::BooleanUnion { .. }
            | FeatureOp::BooleanCut { .. }
            | FeatureOp::BooleanCommon { .. } => {}
            FeatureOp::Box { sx, sy, sz, .. } => {
                add(sx);
                add(sy);
                add(sz);
            }
            FeatureOp::Cylinder { radius, height, .. } => {
                add(radius);
                add(height);
            }
            FeatureOp::Sphere { radius, .. } => add(radius),
            FeatureOp::Cone {
                r_bottom,
                r_top,
                height,
                ..
            } => {
                add(r_bottom);
                add(r_top);
                add(height);
            }
            FeatureOp::Torus {
                major_r, minor_r, ..
            } => {
                add(major_r);
                add(minor_r);
            }
            FeatureOp::Pad {
                profile, height, ..
            } => {
                add(height);
                if let Some(pts) = profile {
                    for [x, y] in pts {
                        add(x);
                        add(y);
                    }
                }
            }
            FeatureOp::Revolve {
                profile, angle_deg, ..
            } => {
                add(angle_deg);
                if let Some(pts) = profile {
                    for [x, y] in pts {
                        add(x);
                        add(y);
                    }
                }
            }
            FeatureOp::Translate { dx, dy, dz, .. } => {
                add(dx);
                add(dy);
                add(dz);
            }
            FeatureOp::Rotate {
                axis, angle_deg, ..
            } => {
                for a in axis {
                    add(a);
                }
                add(angle_deg);
            }
            FeatureOp::Scale { sx, sy, sz, .. } => {
                add(sx);
                add(sy);
                add(sz);
            }
            FeatureOp::Mirror {
                plane_point,
                plane_normal,
                ..
            } => {
                for a in plane_point {
                    add(a);
                }
                for a in plane_normal {
                    add(a);
                }
            }
            FeatureOp::LinearPattern {
                direction, spacing, ..
            } => {
                for a in direction {
                    add(a);
                }
                add(spacing);
            }
            FeatureOp::Chamfer { distance, .. } => add(distance),
            FeatureOp::Fillet { radius, .. } => add(radius),
            FeatureOp::Loft { sections } => {
                for sec in sections {
                    add(&sec.z);
                    if let Some(pts) = &sec.profile {
                        for [x, y] in pts {
                            add(x);
                            add(y);
                        }
                    }
                }
            }
            FeatureOp::PolarPattern {
                axis_origin,
                axis_dir,
                total_angle_deg,
                ..
            } => {
                for a in axis_origin {
                    add(a);
                }
                for a in axis_dir {
                    add(a);
                }
                add(total_angle_deg);
            }
            FeatureOp::Shell { thickness, .. } => add(thickness),
            FeatureOp::Sweep { profile, spine, .. } => {
                if let Some(pts) = profile {
                    for [x, y] in pts {
                        add(x);
                        add(y);
                    }
                }
                if let Some(spts) = spine {
                    for [x, y, z] in spts {
                        add(x);
                        add(y);
                        add(z);
                    }
                }
            }
            FeatureOp::Hole {
                origin,
                direction,
                radius,
                depth,
                ..
            } => {
                for a in origin {
                    add(a);
                }
                for a in direction {
                    add(a);
                }
                add(radius);
                if let Some(d) = depth {
                    add(d);
                }
            }
            FeatureOp::Compound { .. } => {}
        }
        refs
    }
}

/// Serializable feature node definition inside a `DocumentSpec`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeatureNode {
    pub id: String,
    #[serde(flatten)]
    pub op: FeatureOp,
}

/// Declarative JSON document format used by the CLI and parity fixtures.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DocumentSpec {
    #[serde(default = "default_doc_name")]
    pub name: String,
    #[serde(default)]
    pub parameters: BTreeMap<String, ExprValue>,
    #[serde(default)]
    pub features: Vec<FeatureNode>,
    #[serde(default)]
    pub output: Option<String>,
}

fn default_doc_name() -> String {
    "document".to_string()
}

/// Cached evaluation result of a single DAG node.
#[derive(Debug, Clone, PartialEq)]
pub enum NodeOutput {
    Sketch(SolvedSketch),
    Mesh(TriangleMesh),
}

/// Summary returned after an incremental DAG recomputation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RecomputeReport {
    pub evaluated_nodes: Vec<String>,
    pub skipped_nodes: Vec<String>,
    pub resolved_parameters: BTreeMap<String, f64>,
    pub output_node: Option<String>,
}

/// Parametric Document DAG Engine with topological sorting, cycle detection,
/// expression parameters, and dirty-node incremental recomputation.
#[derive(Debug, Clone)]
pub struct Document {
    pub name: String,
    parameters: BTreeMap<String, ExprValue>,
    nodes: BTreeMap<String, FeatureOp>,
    insertion_order: Vec<String>,
    output: Option<String>,
    cache: BTreeMap<String, NodeOutput>,
    dirty: BTreeSet<String>,
    recompute_counts: BTreeMap<String, usize>,
}

impl Document {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            parameters: BTreeMap::new(),
            nodes: BTreeMap::new(),
            insertion_order: Vec::new(),
            output: None,
            cache: BTreeMap::new(),
            dirty: BTreeSet::new(),
            recompute_counts: BTreeMap::new(),
        }
    }

    pub fn from_spec(spec: DocumentSpec) -> CadResult<Self> {
        let mut doc = Self::new(spec.name);
        for (k, v) in spec.parameters {
            doc.parameters.insert(k, v);
        }
        for feat in spec.features {
            doc.add_feature(feat.id, feat.op)?;
        }
        if let Some(out) = spec.output {
            doc.output = Some(out);
        } else {
            doc.output = doc.insertion_order.last().cloned();
        }
        Ok(doc)
    }

    pub fn from_json(json: &str) -> CadResult<Self> {
        let spec: DocumentSpec = serde_json::from_str(json)
            .map_err(|e| CadError::IoError(format!("failed to parse document JSON: {e}")))?;
        Self::from_spec(spec)
    }

    pub fn set_output(&mut self, node_id: impl Into<String>) {
        self.output = Some(node_id.into());
    }

    pub fn output_node_id(&self) -> Option<&str> {
        self.output.as_deref()
    }

    pub fn parameters(&self) -> &BTreeMap<String, ExprValue> {
        &self.parameters
    }

    pub fn feature_order(&self) -> &[String] {
        &self.insertion_order
    }

    pub fn feature_op(&self, id: &str) -> Option<&FeatureOp> {
        self.nodes.get(id)
    }

    /// Export this `Document` back into a deterministic `DocumentSpec`.
    pub fn to_spec(&self) -> DocumentSpec {
        let mut features = Vec::with_capacity(self.insertion_order.len());
        for id in &self.insertion_order {
            if let Some(op) = self.nodes.get(id) {
                features.push(FeatureNode {
                    id: id.clone(),
                    op: op.clone(),
                });
            }
        }
        DocumentSpec {
            name: self.name.clone(),
            parameters: self.parameters.clone(),
            features,
            output: self.output.clone(),
        }
    }

    /// Mark every node dirty and clear the evaluation cache (useful for clean benchmarking).
    pub fn mark_all_dirty(&mut self) {
        self.cache.clear();
        self.dirty = self.nodes.keys().cloned().collect();
    }

    /// Add or replace a feature node and mark it and its downstream dependents dirty.
    pub fn add_feature(&mut self, id: impl Into<String>, op: FeatureOp) -> CadResult<()> {
        let id = id.into();
        if !self.nodes.contains_key(&id) {
            self.insertion_order.push(id.clone());
        }
        self.nodes.insert(id.clone(), op);
        self.mark_dirty_with_dependents(&id);
        Ok(())
    }

    /// Set or update a parameter and mark ONLY affected nodes (and their downstream
    /// dependents) dirty so clean branches are skipped on the next `recompute()`.
    pub fn set_parameter(
        &mut self,
        name: impl Into<String>,
        value: impl Into<ExprValue>,
    ) -> CadResult<()> {
        let name = name.into();
        self.parameters.insert(name.clone(), value.into());

        // Find all parameters transitively depending on `name`
        let mut affected_params = BTreeSet::new();
        affected_params.insert(name);
        let mut changed = true;
        while changed {
            changed = false;
            for (pname, pexpr) in &self.parameters {
                if affected_params.contains(pname) {
                    continue;
                }
                let refs = pexpr.referenced_params();
                if refs.iter().any(|r| affected_params.contains(r)) {
                    affected_params.insert(pname.clone());
                    changed = true;
                }
            }
        }

        // Find all nodes directly referencing any affected parameter
        let affected_nodes: Vec<String> = self
            .nodes
            .iter()
            .filter(|(_, op)| {
                let refs = op.referenced_params();
                refs.iter().any(|r| affected_params.contains(r))
            })
            .map(|(id, _)| id.clone())
            .collect();

        for nid in affected_nodes {
            self.mark_dirty_with_dependents(&nid);
        }
        Ok(())
    }

    /// Number of times a given node has been evaluated across all `recompute()` calls.
    pub fn recompute_count(&self, id: &str) -> usize {
        self.recompute_counts.get(id).copied().unwrap_or(0)
    }

    /// Current dirty node set.
    pub fn dirty_nodes(&self) -> &BTreeSet<String> {
        &self.dirty
    }

    fn mark_dirty_with_dependents(&mut self, root: &str) {
        let mut stack = vec![root.to_string()];
        while let Some(cur) = stack.pop() {
            if !self.dirty.insert(cur.clone()) {
                continue;
            }
            for (nid, op) in &self.nodes {
                if op.node_dependencies().iter().any(|d| d == &cur) {
                    stack.push(nid.clone());
                }
            }
        }
    }

    /// Resolve all parameter expressions in deterministic topological order with cycle detection.
    pub fn resolve_parameters(&self) -> CadResult<BTreeMap<String, f64>> {
        let mut in_deg: BTreeMap<String, usize> = BTreeMap::new();
        let mut dependents: BTreeMap<String, Vec<String>> = BTreeMap::new();

        for (name, expr) in &self.parameters {
            let refs = expr.referenced_params();
            let mut deg = 0usize;
            for r in refs {
                if !self.parameters.contains_key(&r) {
                    return Err(CadError::UnknownParameter(r));
                }
                deg += 1;
                dependents.entry(r).or_default().push(name.clone());
            }
            in_deg.insert(name.clone(), deg);
        }

        let mut ready: BTreeSet<String> = in_deg
            .iter()
            .filter(|(_, &d)| d == 0)
            .map(|(k, _)| k.clone())
            .collect();

        let mut resolved = BTreeMap::new();
        while let Some(cur) = ready.pop_first() {
            if let Some(expr) = self.parameters.get(&cur) {
                let val = expr.eval(&resolved)?;
                resolved.insert(cur.clone(), val);
            }
            if let Some(children) = dependents.get(&cur) {
                for ch in children {
                    if let Some(d) = in_deg.get_mut(ch) {
                        *d = d.saturating_sub(1);
                        if *d == 0 {
                            ready.insert(ch.clone());
                        }
                    }
                }
            }
        }

        if resolved.len() != self.parameters.len() {
            let cycle_nodes: Vec<String> = self
                .parameters
                .keys()
                .filter(|k| !resolved.contains_key(*k))
                .cloned()
                .collect();
            return Err(CadError::CycleDetected(cycle_nodes));
        }

        Ok(resolved)
    }

    /// Deterministic topological sort (Kahn's algorithm) with explicit cycle detection.
    pub fn topological_order(&self) -> CadResult<Vec<String>> {
        let mut in_deg: BTreeMap<String, usize> = BTreeMap::new();
        let mut dependents: BTreeMap<String, Vec<String>> = BTreeMap::new();

        for (id, op) in &self.nodes {
            let deps = op.node_dependencies();
            let unique_deps: BTreeSet<String> = deps.into_iter().collect();
            for dep in &unique_deps {
                if !self.nodes.contains_key(dep) {
                    return Err(CadError::NodeNotFound(dep.clone()));
                }
                dependents.entry(dep.clone()).or_default().push(id.clone());
            }
            in_deg.insert(id.clone(), unique_deps.len());
        }

        let mut ready: BTreeSet<String> = in_deg
            .iter()
            .filter(|(_, &d)| d == 0)
            .map(|(k, _)| k.clone())
            .collect();

        let mut order = Vec::with_capacity(self.nodes.len());
        while let Some(cur) = ready.pop_first() {
            order.push(cur.clone());
            if let Some(children) = dependents.get(&cur) {
                for ch in children {
                    if let Some(d) = in_deg.get_mut(ch) {
                        *d = d.saturating_sub(1);
                        if *d == 0 {
                            ready.insert(ch.clone());
                        }
                    }
                }
            }
        }

        if order.len() != self.nodes.len() {
            let in_cycle: Vec<String> = self
                .nodes
                .keys()
                .filter(|k| !order.contains(*k))
                .cloned()
                .collect();
            return Err(CadError::CycleDetected(in_cycle));
        }

        Ok(order)
    }

    /// Partition DAG nodes into deterministic topological waves/levels where all nodes in the
    /// same wave have zero dependencies on each other and can be evaluated in parallel.
    pub fn topological_levels(&self) -> CadResult<Vec<Vec<String>>> {
        let mut in_deg: BTreeMap<String, usize> = BTreeMap::new();
        let mut dependents: BTreeMap<String, Vec<String>> = BTreeMap::new();

        for (id, op) in &self.nodes {
            let deps = op.node_dependencies();
            let unique_deps: BTreeSet<String> = deps.into_iter().collect();
            for dep in &unique_deps {
                if !self.nodes.contains_key(dep) {
                    return Err(CadError::NodeNotFound(dep.clone()));
                }
                dependents.entry(dep.clone()).or_default().push(id.clone());
            }
            in_deg.insert(id.clone(), unique_deps.len());
        }

        let mut current_wave: BTreeSet<String> = in_deg
            .iter()
            .filter(|(_, &d)| d == 0)
            .map(|(k, _)| k.clone())
            .collect();

        let mut levels: Vec<Vec<String>> = Vec::new();
        let mut scheduled = 0usize;

        while !current_wave.is_empty() {
            let wave_vec: Vec<String> = current_wave.into_iter().collect();
            scheduled += wave_vec.len();
            let mut next_wave: BTreeSet<String> = BTreeSet::new();

            for cur in &wave_vec {
                if let Some(children) = dependents.get(cur) {
                    for ch in children {
                        if let Some(d) = in_deg.get_mut(ch) {
                            *d = d.saturating_sub(1);
                            if *d == 0 {
                                next_wave.insert(ch.clone());
                            }
                        }
                    }
                }
            }

            levels.push(wave_vec);
            current_wave = next_wave;
        }

        if scheduled != self.nodes.len() {
            let scheduled_set: BTreeSet<&str> = levels
                .iter()
                .flat_map(|w| w.iter().map(|s| s.as_str()))
                .collect();
            let in_cycle: Vec<String> = self
                .nodes
                .keys()
                .filter(|k| !scheduled_set.contains(k.as_str()))
                .cloned()
                .collect();
            return Err(CadError::CycleDetected(in_cycle));
        }

        Ok(levels)
    }

    /// Incrementally recompute ONLY dirty nodes in parallel across independent DAG levels
    /// using `std::thread::scope`. Produces bit-for-bit identical output to `recompute()`.
    pub fn recompute_parallel(&mut self) -> CadResult<RecomputeReport> {
        let params = self.resolve_parameters()?;
        let levels = self.topological_levels()?;

        let max_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(2)
            .max(1);

        let mut evaluated_nodes = Vec::new();
        let mut skipped_nodes = Vec::new();

        for wave in levels {
            let mut dirty_work: Vec<(String, FeatureOp)> = Vec::new();
            for nid in wave {
                if !self.dirty.contains(&nid) && self.cache.contains_key(&nid) {
                    skipped_nodes.push(nid);
                } else if let Some(op) = self.nodes.get(&nid).cloned() {
                    dirty_work.push((nid, op));
                }
            }

            if dirty_work.is_empty() {
                continue;
            }

            let wave_cost: usize = dirty_work.iter().map(|(_, op)| op.estimated_cost()).sum();
            let level_results: Vec<(String, CadResult<NodeOutput>)> =
                if dirty_work.len() == 1 || max_threads == 1 || wave_cost < 120 {
                    dirty_work
                        .iter()
                        .map(|(nid, op)| (nid.clone(), self.eval_node(op, &params)))
                        .collect()
                } else {
                    let worker_count = max_threads.min(dirty_work.len());
                    let chunk_size = dirty_work.len().div_ceil(worker_count);
                    let doc_ref: &Document = &*self;
                    let params_ref: &BTreeMap<String, f64> = &params;

                    let chunk_outputs: Vec<Vec<(String, CadResult<NodeOutput>)>> =
                        std::thread::scope(|scope| {
                            let mut handles = Vec::with_capacity(worker_count);
                            for chunk in dirty_work.chunks(chunk_size) {
                                handles.push(scope.spawn(move || {
                                    let mut local = Vec::with_capacity(chunk.len());
                                    for (nid, op) in chunk {
                                        local
                                            .push((nid.clone(), doc_ref.eval_node(op, params_ref)));
                                    }
                                    local
                                }));
                            }
                            let mut collected = Vec::with_capacity(handles.len());
                            for h in handles {
                                match h.join() {
                                    Ok(batch) => collected.push(batch),
                                    Err(_) => collected.push(vec![(
                                        String::new(),
                                        Err(CadError::InvalidGeometry(
                                            "parallel DAG worker thread aborted".to_string(),
                                        )),
                                    )]),
                                }
                            }
                            collected
                        });

                    chunk_outputs.into_iter().flatten().collect()
                };

            for (nid, res) in level_results {
                let output = res?;
                self.cache.insert(nid.clone(), output);
                self.dirty.remove(&nid);
                *self.recompute_counts.entry(nid.clone()).or_insert(0) += 1;
                evaluated_nodes.push(nid);
            }
        }

        Ok(RecomputeReport {
            evaluated_nodes,
            skipped_nodes,
            resolved_parameters: params,
            output_node: self.output.clone(),
        })
    }

    /// Incrementally recompute ONLY dirty nodes in topological order.
    pub fn recompute(&mut self) -> CadResult<RecomputeReport> {
        let params = self.resolve_parameters()?;
        let order = self.topological_order()?;

        let mut evaluated_nodes = Vec::new();
        let mut skipped_nodes = Vec::new();

        for nid in order {
            if !self.dirty.contains(&nid) && self.cache.contains_key(&nid) {
                skipped_nodes.push(nid);
                continue;
            }
            let Some(op) = self.nodes.get(&nid).cloned() else {
                continue;
            };
            let output = self.eval_node(&op, &params)?;
            self.cache.insert(nid.clone(), output);
            self.dirty.remove(&nid);
            *self.recompute_counts.entry(nid.clone()).or_insert(0) += 1;
            evaluated_nodes.push(nid);
        }

        Ok(RecomputeReport {
            evaluated_nodes,
            skipped_nodes,
            resolved_parameters: params,
            output_node: self.output.clone(),
        })
    }

    fn eval_node(&self, op: &FeatureOp, params: &BTreeMap<String, f64>) -> CadResult<NodeOutput> {
        let eval_profile = |sketch: &Option<String>,
                            profile: &Option<Vec<[ExprValue; 2]>>|
         -> CadResult<Vec<Vec2>> {
            if let Some(sk_id) = sketch {
                let solved = self.get_sketch(sk_id)?;
                solved.to_polygon()
            } else if let Some(pts) = profile {
                let mut out = Vec::with_capacity(pts.len());
                for [x, y] in pts {
                    out.push(Vec2(x.eval(params)?, y.eval(params)?));
                }
                Ok(out)
            } else {
                Err(CadError::InvalidProfile(
                    "feature requires either `sketch` or inline `profile`".to_string(),
                ))
            }
        };

        match op {
            FeatureOp::Sketch { sketch } => Ok(NodeOutput::Sketch(sketch.solve()?)),
            FeatureOp::Box { sx, sy, sz, center } => Ok(NodeOutput::Mesh(try_make_box(
                sx.eval(params)?,
                sy.eval(params)?,
                sz.eval(params)?,
                *center,
            )?)),
            FeatureOp::Cylinder {
                radius,
                height,
                segments,
            } => Ok(NodeOutput::Mesh(try_make_cylinder(
                radius.eval(params)?,
                height.eval(params)?,
                *segments,
            )?)),
            FeatureOp::Sphere {
                radius,
                u_segments,
                v_segments,
            } => Ok(NodeOutput::Mesh(make_sphere(
                radius.eval(params)?,
                *u_segments,
                *v_segments,
            )?)),
            FeatureOp::Cone {
                r_bottom,
                r_top,
                height,
                segments,
            } => Ok(NodeOutput::Mesh(make_cone(
                r_bottom.eval(params)?,
                r_top.eval(params)?,
                height.eval(params)?,
                *segments,
            )?)),
            FeatureOp::Torus {
                major_r,
                minor_r,
                major_segments,
                minor_segments,
            } => Ok(NodeOutput::Mesh(make_torus(
                major_r.eval(params)?,
                minor_r.eval(params)?,
                *major_segments,
                *minor_segments,
            )?)),
            FeatureOp::Pad {
                sketch,
                profile,
                height,
                symmetric,
            } => {
                let poly = eval_profile(sketch, profile)?;
                let mesh = pad_polygon(&poly, height.eval(params)?, *symmetric)?;
                Ok(NodeOutput::Mesh(mesh))
            }
            FeatureOp::Revolve {
                sketch,
                profile,
                axis,
                angle_deg,
                segments,
            } => {
                let poly = eval_profile(sketch, profile)?;
                let mesh = revolve_profile(&poly, *axis, angle_deg.eval(params)?, *segments)?;
                Ok(NodeOutput::Mesh(mesh))
            }
            FeatureOp::Translate { input, dx, dy, dz } => {
                let m = self.get_mesh(input)?.clone();
                Ok(NodeOutput::Mesh(translate_mesh(
                    m,
                    dx.eval(params)?,
                    dy.eval(params)?,
                    dz.eval(params)?,
                )))
            }
            FeatureOp::Rotate {
                input,
                axis,
                angle_deg,
            } => {
                let m = self.get_mesh(input)?.clone();
                let ax = Vec3(
                    axis[0].eval(params)?,
                    axis[1].eval(params)?,
                    axis[2].eval(params)?,
                );
                Ok(NodeOutput::Mesh(rotate_mesh(
                    m,
                    ax,
                    angle_deg.eval(params)?,
                )?))
            }
            FeatureOp::Scale { input, sx, sy, sz } => {
                let m = self.get_mesh(input)?.clone();
                Ok(NodeOutput::Mesh(scale_mesh(
                    m,
                    sx.eval(params)?,
                    sy.eval(params)?,
                    sz.eval(params)?,
                )))
            }
            FeatureOp::Mirror {
                input,
                plane_point,
                plane_normal,
            } => {
                let m = self.get_mesh(input)?.clone();
                let pt = Vec3(
                    plane_point[0].eval(params)?,
                    plane_point[1].eval(params)?,
                    plane_point[2].eval(params)?,
                );
                let norm = Vec3(
                    plane_normal[0].eval(params)?,
                    plane_normal[1].eval(params)?,
                    plane_normal[2].eval(params)?,
                );
                Ok(NodeOutput::Mesh(mirror_mesh(m, pt, norm)?))
            }
            FeatureOp::LinearPattern {
                input,
                direction,
                spacing,
                count,
                fuse,
            } => {
                let m = self.get_mesh(input)?;
                let dir = Vec3(
                    direction[0].eval(params)?,
                    direction[1].eval(params)?,
                    direction[2].eval(params)?,
                );
                Ok(NodeOutput::Mesh(linear_pattern(
                    m,
                    dir,
                    spacing.eval(params)?,
                    *count,
                    *fuse,
                )?))
            }
            FeatureOp::BooleanUnion { left, right } => {
                let a = self.get_mesh(left)?;
                let b = self.get_mesh(right)?;
                Ok(NodeOutput::Mesh(csg_union(a, b)?))
            }
            FeatureOp::BooleanCut { base, tool } => {
                let a = self.get_mesh(base)?;
                let b = self.get_mesh(tool)?;
                Ok(NodeOutput::Mesh(csg_cut(a, b)?))
            }
            FeatureOp::BooleanCommon { left, right } => {
                let a = self.get_mesh(left)?;
                let b = self.get_mesh(right)?;
                Ok(NodeOutput::Mesh(csg_common(a, b)?))
            }
            FeatureOp::Chamfer {
                input,
                distance,
                edges,
            } => {
                let m = self.get_mesh(input)?;
                Ok(NodeOutput::Mesh(chamfer_mesh(
                    m,
                    distance.eval(params)?,
                    *edges,
                )?))
            }
            FeatureOp::Fillet {
                input,
                radius,
                segments,
                edges,
            } => {
                let m = self.get_mesh(input)?;
                Ok(NodeOutput::Mesh(fillet_mesh(
                    m,
                    radius.eval(params)?,
                    *segments,
                    *edges,
                )?))
            }
            FeatureOp::Loft { sections } => {
                let mut evaled: Vec<(Vec<Vec2>, f64)> = Vec::with_capacity(sections.len());
                for sec in sections {
                    let poly = eval_profile(&sec.sketch, &sec.profile)?;
                    let z = sec.z.eval(params)?;
                    evaled.push((poly, z));
                }
                Ok(NodeOutput::Mesh(loft_sections(&evaled)?))
            }
            FeatureOp::PolarPattern {
                input,
                axis_origin,
                axis_dir,
                count,
                total_angle_deg,
                fuse,
            } => {
                let m = self.get_mesh(input)?;
                let orig = Vec3(
                    axis_origin[0].eval(params)?,
                    axis_origin[1].eval(params)?,
                    axis_origin[2].eval(params)?,
                );
                let dir = Vec3(
                    axis_dir[0].eval(params)?,
                    axis_dir[1].eval(params)?,
                    axis_dir[2].eval(params)?,
                );
                Ok(NodeOutput::Mesh(polar_pattern(
                    m,
                    orig,
                    dir,
                    *count,
                    total_angle_deg.eval(params)?,
                    *fuse,
                )?))
            }
            FeatureOp::Shell {
                input,
                thickness,
                open_top,
            } => {
                let m = self.get_mesh(input)?;
                Ok(NodeOutput::Mesh(shell_mesh(
                    m,
                    thickness.eval(params)?,
                    *open_top,
                )?))
            }
            FeatureOp::Sweep {
                sketch,
                profile,
                spine,
                nurbs_spine,
                spine_segments,
                closed,
                frame_mode,
            } => {
                let poly = eval_profile(sketch, profile)?;
                if let Some(curve) = nurbs_spine {
                    Ok(NodeOutput::Mesh(sweep_profile_along_nurbs(
                        &poly,
                        curve,
                        *spine_segments,
                        *frame_mode,
                    )?))
                } else if let Some(spts) = spine {
                    let mut pts3 = Vec::with_capacity(spts.len());
                    for [x, y, z] in spts {
                        pts3.push(Vec3(x.eval(params)?, y.eval(params)?, z.eval(params)?));
                    }
                    Ok(NodeOutput::Mesh(sweep_profile_along_points(
                        &poly,
                        &pts3,
                        *closed,
                        *frame_mode,
                    )?))
                } else {
                    Err(CadError::InvalidGeometry(
                        "Sweep requires either `spine` or `nurbs_spine`".to_string(),
                    ))
                }
            }
            FeatureOp::Hole {
                input,
                origin,
                direction,
                radius,
                depth,
                head,
                segments,
            } => {
                let m = self.get_mesh(input)?;
                let orig = Vec3(
                    origin[0].eval(params)?,
                    origin[1].eval(params)?,
                    origin[2].eval(params)?,
                );
                let dir = Vec3(
                    direction[0].eval(params)?,
                    direction[1].eval(params)?,
                    direction[2].eval(params)?,
                );
                let d_opt = match depth {
                    Some(d) => Some(d.eval(params)?),
                    None => None,
                };
                let spec = HoleSpec {
                    origin: orig,
                    direction: dir,
                    radius: radius.eval(params)?,
                    depth: d_opt,
                    head: *head,
                    segments: *segments,
                };
                Ok(NodeOutput::Mesh(hole_mesh(m, &spec)?))
            }
            FeatureOp::Compound { inputs } => {
                let mut acc = TriangleMesh::empty();
                for inp in inputs {
                    let m = self.get_mesh(inp)?;
                    acc.append(m);
                }
                Ok(NodeOutput::Mesh(acc))
            }
        }
    }

    pub fn get_mesh(&self, id: &str) -> CadResult<&TriangleMesh> {
        match self.cache.get(id) {
            Some(NodeOutput::Mesh(m)) => Ok(m),
            Some(NodeOutput::Sketch(_)) => Err(CadError::NodeTypeMismatch {
                node: id.to_string(),
                expected: "Mesh".to_string(),
                actual: "Sketch".to_string(),
            }),
            None => Err(CadError::NodeNotFound(id.to_string())),
        }
    }

    pub fn get_sketch(&self, id: &str) -> CadResult<&SolvedSketch> {
        match self.cache.get(id) {
            Some(NodeOutput::Sketch(s)) => Ok(s),
            Some(NodeOutput::Mesh(_)) => Err(CadError::NodeTypeMismatch {
                node: id.to_string(),
                expected: "Sketch".to_string(),
                actual: "Mesh".to_string(),
            }),
            None => Err(CadError::NodeNotFound(id.to_string())),
        }
    }

    /// Retrieve the mesh of the designated output node (or the last feature node).
    pub fn output_mesh(&self) -> CadResult<&TriangleMesh> {
        let out_id = self
            .output
            .as_deref()
            .or_else(|| self.insertion_order.last().map(|s| s.as_str()))
            .ok_or_else(|| CadError::NodeNotFound("document has no output node".to_string()))?;
        self.get_mesh(out_id)
    }
}
