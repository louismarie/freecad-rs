use crate::error::{CadError, CadResult};
use crate::math::{numerical_rank, solve_linear_system, Vec2};
use crate::spreadsheet::ExprValue;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// 2D point entity in a parametric sketch.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SketchPoint {
    pub id: String,
    pub x: f64,
    pub y: f64,
}

/// 2D line segment connecting two sketch points.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SketchLine {
    pub id: String,
    pub p1: String,
    pub p2: String,
}

/// 2D circle defined by center point and radius.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SketchCircle {
    pub id: String,
    pub center: String,
    pub radius: f64,
}

/// 2D circular arc defined by center, start, end points and radius.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SketchArc {
    pub id: String,
    pub center: String,
    pub start: String,
    pub end: String,
    pub radius: f64,
}

/// 2D axis-aligned rectangle defined by 4 corner point IDs (CCW: p0, p1, p2, p3).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SketchRectangle {
    pub id: String,
    pub p0: String,
    pub p1: String,
    pub p2: String,
    pub p3: String,
}

/// 2D geometric constraint.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Constraint2D {
    Fixed {
        point: String,
        x: f64,
        y: f64,
    },
    Coincident {
        p1: String,
        p2: String,
    },
    Horizontal {
        p1: String,
        p2: String,
    },
    Vertical {
        p1: String,
        p2: String,
    },
    Distance {
        p1: String,
        p2: String,
        value: f64,
    },
    HorizontalDistance {
        p1: String,
        p2: String,
        value: f64,
    },
    VerticalDistance {
        p1: String,
        p2: String,
        value: f64,
    },
    Radius {
        entity: String,
        value: f64,
    },
    EqualLength {
        line1: String,
        line2: String,
    },
    Perpendicular {
        line1: String,
        line2: String,
    },
    Parallel {
        line1: String,
        line2: String,
    },
    Angle {
        line1: String,
        line2: String,
        angle_deg: f64,
    },
    Symmetric {
        p1: String,
        p2: String,
        axis: String,
    },
    Tangent {
        line: String,
        circle: String,
    },
}

/// Degrees-of-freedom classification for a solved sketch.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DofStatus {
    FullyConstrained,
    UnderConstrained,
    OverConstrained,
    Conflicting,
}

/// Parametric 2D sketch specification.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct Sketch2D {
    #[serde(default)]
    pub points: Vec<SketchPoint>,
    #[serde(default)]
    pub lines: Vec<SketchLine>,
    #[serde(default)]
    pub circles: Vec<SketchCircle>,
    #[serde(default)]
    pub arcs: Vec<SketchArc>,
    #[serde(default)]
    pub rectangles: Vec<SketchRectangle>,
    #[serde(default)]
    pub constraints: Vec<Constraint2D>,
    /// Optional explicit ordered point IDs forming the closed 2D profile.
    #[serde(default)]
    pub profile: Vec<String>,
    /// Optional parametric dimension expressions bound to sketch points, radii, or constraints.
    /// Supported keys:
    /// - `point.<id>.x`, `point.<id>.y`
    /// - `circle.<id>.radius`, `circle.<id>.diameter`, `arc.<id>.radius`
    /// - `constraint.<idx>` (Distance/HorizontalDistance/VerticalDistance/Radius/Angle)
    /// - `constraint.<idx>.x`, `constraint.<idx>.y` (Fixed)
    /// - `distance.<p1>.<p2>`, `hdist.<p1>.<p2>`, `vdist.<p1>.<p2>`
    /// - `radius.<entity>`, `angle.<line1>.<line2>`
    #[serde(default)]
    pub expressions: BTreeMap<String, ExprValue>,
}

impl Sketch2D {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_point(&mut self, id: impl Into<String>, x: f64, y: f64) -> &mut Self {
        self.points.push(SketchPoint {
            id: id.into(),
            x,
            y,
        });
        self
    }

    pub fn add_line(
        &mut self,
        id: impl Into<String>,
        p1: impl Into<String>,
        p2: impl Into<String>,
    ) -> &mut Self {
        self.lines.push(SketchLine {
            id: id.into(),
            p1: p1.into(),
            p2: p2.into(),
        });
        self
    }

    pub fn add_circle(
        &mut self,
        id: impl Into<String>,
        center: impl Into<String>,
        radius: f64,
    ) -> &mut Self {
        self.circles.push(SketchCircle {
            id: id.into(),
            center: center.into(),
            radius,
        });
        self
    }

    pub fn add_arc(
        &mut self,
        id: impl Into<String>,
        center: impl Into<String>,
        start: impl Into<String>,
        end: impl Into<String>,
        radius: f64,
    ) -> &mut Self {
        self.arcs.push(SketchArc {
            id: id.into(),
            center: center.into(),
            start: start.into(),
            end: end.into(),
            radius,
        });
        self
    }

    pub fn add_rectangle(
        &mut self,
        id: impl Into<String>,
        p0: impl Into<String>,
        p1: impl Into<String>,
        p2: impl Into<String>,
        p3: impl Into<String>,
    ) -> &mut Self {
        self.rectangles.push(SketchRectangle {
            id: id.into(),
            p0: p0.into(),
            p1: p1.into(),
            p2: p2.into(),
            p3: p3.into(),
        });
        self
    }

    pub fn add_constraint(&mut self, c: Constraint2D) -> &mut Self {
        self.constraints.push(c);
        self
    }

    /// Bind a parametric expression to a sketch dimension/constraint key.
    pub fn add_expression(
        &mut self,
        target: impl Into<String>,
        expr: impl Into<ExprValue>,
    ) -> &mut Self {
        self.expressions.insert(target.into(), expr.into());
        self
    }

    /// Collect all parameter identifiers referenced by sketch expressions.
    pub fn referenced_params(&self) -> BTreeSet<String> {
        let mut refs = BTreeSet::new();
        for expr in self.expressions.values() {
            refs.extend(expr.referenced_params());
        }
        refs
    }

    /// Produce a concrete copy of this sketch with all parametric `expressions` evaluated
    /// against `params` and applied to the targeted points, circles, arcs, and constraints.
    pub fn with_evaluated_expressions(&self, params: &BTreeMap<String, f64>) -> CadResult<Self> {
        if self.expressions.is_empty() {
            return Ok(self.clone());
        }
        let mut out = self.clone();
        for (target, expr) in &self.expressions {
            let val = expr.eval(params)?;
            let parts: Vec<&str> = target.split('.').collect();
            match parts.as_slice() {
                ["point", pid, "x"] => {
                    let pt = out
                        .points
                        .iter_mut()
                        .find(|p| p.id == *pid)
                        .ok_or_else(|| CadError::SketchEntityNotFound((*pid).to_string()))?;
                    pt.x = val;
                }
                ["point", pid, "y"] => {
                    let pt = out
                        .points
                        .iter_mut()
                        .find(|p| p.id == *pid)
                        .ok_or_else(|| CadError::SketchEntityNotFound((*pid).to_string()))?;
                    pt.y = val;
                }
                ["circle", cid, "radius"] => {
                    let c = out
                        .circles
                        .iter_mut()
                        .find(|c| c.id == *cid)
                        .ok_or_else(|| CadError::SketchEntityNotFound((*cid).to_string()))?;
                    c.radius = val;
                }
                ["circle", cid, "diameter"] => {
                    let c = out
                        .circles
                        .iter_mut()
                        .find(|c| c.id == *cid)
                        .ok_or_else(|| CadError::SketchEntityNotFound((*cid).to_string()))?;
                    c.radius = val * 0.5;
                }
                ["arc", aid, "radius"] => {
                    let a = out
                        .arcs
                        .iter_mut()
                        .find(|a| a.id == *aid)
                        .ok_or_else(|| CadError::SketchEntityNotFound((*aid).to_string()))?;
                    a.radius = val;
                }
                ["constraint", idx_str] => {
                    let idx: usize = idx_str.parse().map_err(|_| CadError::InvalidParameter {
                        name: target.clone(),
                        reason: "invalid constraint index".to_string(),
                    })?;
                    let c = out.constraints.get_mut(idx).ok_or_else(|| {
                        CadError::SketchEntityNotFound(format!("constraint[{idx}]"))
                    })?;
                    match c {
                        Constraint2D::Distance { value, .. }
                        | Constraint2D::HorizontalDistance { value, .. }
                        | Constraint2D::VerticalDistance { value, .. }
                        | Constraint2D::Radius { value, .. } => *value = val,
                        Constraint2D::Angle { angle_deg, .. } => *angle_deg = val,
                        _ => {
                            return Err(CadError::InvalidParameter {
                                name: target.clone(),
                                reason: "constraint does not accept a scalar expression"
                                    .to_string(),
                            });
                        }
                    }
                }
                ["constraint", idx_str, axis] if *axis == "x" || *axis == "y" => {
                    let idx: usize = idx_str.parse().map_err(|_| CadError::InvalidParameter {
                        name: target.clone(),
                        reason: "invalid constraint index".to_string(),
                    })?;
                    let c = out.constraints.get_mut(idx).ok_or_else(|| {
                        CadError::SketchEntityNotFound(format!("constraint[{idx}]"))
                    })?;
                    match c {
                        Constraint2D::Fixed { x, y, .. } => {
                            if *axis == "x" {
                                *x = val;
                            } else {
                                *y = val;
                            }
                        }
                        _ => {
                            return Err(CadError::InvalidParameter {
                                name: target.clone(),
                                reason: "only Fixed constraints accept .x/.y expressions"
                                    .to_string(),
                            });
                        }
                    }
                }
                ["distance", a, b] => {
                    let mut matched = false;
                    for c in &mut out.constraints {
                        if let Constraint2D::Distance { p1, p2, value } = c {
                            if (p1 == a && p2 == b) || (p1 == b && p2 == a) {
                                *value = val;
                                matched = true;
                            }
                        }
                    }
                    if !matched {
                        return Err(CadError::SketchEntityNotFound(target.clone()));
                    }
                }
                ["hdist", a, b] => {
                    let mut matched = false;
                    for c in &mut out.constraints {
                        if let Constraint2D::HorizontalDistance { p1, p2, value } = c {
                            if (p1 == a && p2 == b) || (p1 == b && p2 == a) {
                                *value = val;
                                matched = true;
                            }
                        }
                    }
                    if !matched {
                        return Err(CadError::SketchEntityNotFound(target.clone()));
                    }
                }
                ["vdist", a, b] => {
                    let mut matched = false;
                    for c in &mut out.constraints {
                        if let Constraint2D::VerticalDistance { p1, p2, value } = c {
                            if (p1 == a && p2 == b) || (p1 == b && p2 == a) {
                                *value = val;
                                matched = true;
                            }
                        }
                    }
                    if !matched {
                        return Err(CadError::SketchEntityNotFound(target.clone()));
                    }
                }
                ["radius", ent] => {
                    let mut matched = false;
                    for c in &mut out.constraints {
                        if let Constraint2D::Radius { entity, value } = c {
                            if entity == ent {
                                *value = val;
                                matched = true;
                            }
                        }
                    }
                    if !matched {
                        return Err(CadError::SketchEntityNotFound(target.clone()));
                    }
                }
                ["angle", l1, l2] => {
                    let mut matched = false;
                    for c in &mut out.constraints {
                        if let Constraint2D::Angle {
                            line1,
                            line2,
                            angle_deg,
                        } = c
                        {
                            if (line1 == l1 && line2 == l2) || (line1 == l2 && line2 == l1) {
                                *angle_deg = val;
                                matched = true;
                            }
                        }
                    }
                    if !matched {
                        return Err(CadError::SketchEntityNotFound(target.clone()));
                    }
                }
                _ => {
                    return Err(CadError::InvalidParameter {
                        name: target.clone(),
                        reason: "unsupported sketch expression target key".to_string(),
                    });
                }
            }
        }
        Ok(out)
    }

    /// Solve the sketch using damped Newton-Raphson / Levenberg-Marquardt with
    /// Gauss-Seidel saddle-escape fallback.
    pub fn solve(&self) -> CadResult<SolvedSketch> {
        self.solve_with_options(250, 1e-9)
    }

    /// Solve the sketch with configurable max iterations and convergence tolerance.
    pub fn solve_with_options(&self, max_iters: usize, tol: f64) -> CadResult<SolvedSketch> {
        // 1. Collect deterministic variable table:
        //    Each point -> (x_idx, y_idx)
        //    Each circle/arc -> r_idx
        let mut pt_map: BTreeMap<String, (usize, usize)> = BTreeMap::new();
        let mut rad_map: BTreeMap<String, usize> = BTreeMap::new();
        let mut circle_center_map: BTreeMap<String, (usize, usize)> = BTreeMap::new();
        let mut vars: Vec<f64> = Vec::new();

        for p in &self.points {
            if !p.x.is_finite() || !p.y.is_finite() {
                return Err(CadError::InvalidParameter {
                    name: p.id.clone(),
                    reason: "non-finite initial point coordinates".to_string(),
                });
            }
            if !pt_map.contains_key(&p.id) {
                let ix = vars.len();
                vars.push(p.x);
                let iy = vars.len();
                vars.push(p.y);
                pt_map.insert(p.id.clone(), (ix, iy));
            }
        }

        for c in &self.circles {
            if !c.radius.is_finite() {
                return Err(CadError::InvalidParameter {
                    name: c.id.clone(),
                    reason: "non-finite circle radius".to_string(),
                });
            }
            let center_var = pt_map
                .get(&c.center)
                .copied()
                .ok_or_else(|| CadError::SketchEntityNotFound(c.center.clone()))?;
            if !rad_map.contains_key(&c.id) {
                let ir = vars.len();
                vars.push(c.radius);
                rad_map.insert(c.id.clone(), ir);
                circle_center_map.insert(c.id.clone(), center_var);
            }
        }

        for a in &self.arcs {
            if !a.radius.is_finite() {
                return Err(CadError::InvalidParameter {
                    name: a.id.clone(),
                    reason: "non-finite arc radius".to_string(),
                });
            }
            for pid in [&a.center, &a.start, &a.end] {
                if !pt_map.contains_key(pid) {
                    return Err(CadError::SketchEntityNotFound(pid.clone()));
                }
            }
            if !rad_map.contains_key(&a.id) {
                let ir = vars.len();
                vars.push(a.radius);
                rad_map.insert(a.id.clone(), ir);
                if let Some(&center_var) = pt_map.get(&a.center) {
                    circle_center_map.insert(a.id.clone(), center_var);
                }
            }
        }

        // 2. Build line table (explicit lines + rectangle edges)
        type PointVarPair = (usize, usize);
        let mut line_map: BTreeMap<String, (PointVarPair, PointVarPair)> = BTreeMap::new();
        let mut all_lines: Vec<(String, String)> = Vec::new();

        for l in &self.lines {
            let p1 = pt_map
                .get(&l.p1)
                .copied()
                .ok_or_else(|| CadError::SketchEntityNotFound(l.p1.clone()))?;
            let p2 = pt_map
                .get(&l.p2)
                .copied()
                .ok_or_else(|| CadError::SketchEntityNotFound(l.p2.clone()))?;
            line_map.insert(l.id.clone(), (p1, p2));
            all_lines.push((l.p1.clone(), l.p2.clone()));
        }

        let mut expanded_constraints = self.constraints.clone();

        for rect in &self.rectangles {
            let corners = [&rect.p0, &rect.p1, &rect.p2, &rect.p3];
            for pid in corners {
                if !pt_map.contains_key(pid) {
                    return Err(CadError::SketchEntityNotFound(pid.clone()));
                }
            }
            let edge_pairs = [
                (format!("{}_bottom", rect.id), &rect.p0, &rect.p1),
                (format!("{}_right", rect.id), &rect.p1, &rect.p2),
                (format!("{}_top", rect.id), &rect.p2, &rect.p3),
                (format!("{}_left", rect.id), &rect.p3, &rect.p0),
            ];
            for (eid, a, b) in edge_pairs {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(a), pt_map.get(b)) {
                    line_map.insert(eid, (pa, pb));
                    all_lines.push((a.clone(), b.clone()));
                }
            }
            expanded_constraints.push(Constraint2D::Horizontal {
                p1: rect.p0.clone(),
                p2: rect.p1.clone(),
            });
            expanded_constraints.push(Constraint2D::Vertical {
                p1: rect.p1.clone(),
                p2: rect.p2.clone(),
            });
            expanded_constraints.push(Constraint2D::Horizontal {
                p1: rect.p2.clone(),
                p2: rect.p3.clone(),
            });
            expanded_constraints.push(Constraint2D::Vertical {
                p1: rect.p3.clone(),
                p2: rect.p0.clone(),
            });
        }

        // 3. Compile equations
        let mut eqs: Vec<CompiledEquation> = Vec::new();

        // Implicit arc radial equations: dist(center, start) == radius, dist(center, end) == radius
        for a in &self.arcs {
            if let (Some(&pc), Some(&ps), Some(&pe), Some(&ir)) = (
                pt_map.get(&a.center),
                pt_map.get(&a.start),
                pt_map.get(&a.end),
                rad_map.get(&a.id),
            ) {
                eqs.push(CompiledEquation::PointOnCircle {
                    center: pc,
                    point: ps,
                    radius_var: ir,
                });
                eqs.push(CompiledEquation::PointOnCircle {
                    center: pc,
                    point: pe,
                    radius_var: ir,
                });
            }
        }

        for c in &expanded_constraints {
            match c {
                Constraint2D::Fixed { point, x, y } => {
                    if !x.is_finite() || !y.is_finite() {
                        return Err(CadError::InvalidParameter {
                            name: point.clone(),
                            reason: "non-finite Fixed constraint value".to_string(),
                        });
                    }
                    let p = pt_map
                        .get(point)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(point.clone()))?;
                    eqs.push(CompiledEquation::FixedCoord {
                        var: p.0,
                        target: *x,
                    });
                    eqs.push(CompiledEquation::FixedCoord {
                        var: p.1,
                        target: *y,
                    });
                }
                Constraint2D::Coincident { p1, p2 } => {
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    eqs.push(CompiledEquation::DiffCoord {
                        var_a: a.0,
                        var_b: b.0,
                        target: 0.0,
                    });
                    eqs.push(CompiledEquation::DiffCoord {
                        var_a: a.1,
                        var_b: b.1,
                        target: 0.0,
                    });
                }
                Constraint2D::Horizontal { p1, p2 } => {
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    eqs.push(CompiledEquation::DiffCoord {
                        var_a: a.1,
                        var_b: b.1,
                        target: 0.0,
                    });
                }
                Constraint2D::Vertical { p1, p2 } => {
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    eqs.push(CompiledEquation::DiffCoord {
                        var_a: a.0,
                        var_b: b.0,
                        target: 0.0,
                    });
                }
                Constraint2D::Distance { p1, p2, value } => {
                    if !value.is_finite() || *value < 0.0 {
                        return Err(CadError::InvalidParameter {
                            name: "distance".to_string(),
                            reason: "distance must be finite and non-negative".to_string(),
                        });
                    }
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    eqs.push(CompiledEquation::Distance {
                        p1: a,
                        p2: b,
                        value: *value,
                    });
                }
                Constraint2D::HorizontalDistance { p1, p2, value } => {
                    if !value.is_finite() {
                        return Err(CadError::InvalidParameter {
                            name: "horizontal_distance".to_string(),
                            reason: "must be finite".to_string(),
                        });
                    }
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    eqs.push(CompiledEquation::DiffCoord {
                        var_a: b.0,
                        var_b: a.0,
                        target: *value,
                    });
                }
                Constraint2D::VerticalDistance { p1, p2, value } => {
                    if !value.is_finite() {
                        return Err(CadError::InvalidParameter {
                            name: "vertical_distance".to_string(),
                            reason: "must be finite".to_string(),
                        });
                    }
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    eqs.push(CompiledEquation::DiffCoord {
                        var_a: b.1,
                        var_b: a.1,
                        target: *value,
                    });
                }
                Constraint2D::Radius { entity, value } => {
                    if !value.is_finite() || *value <= 0.0 {
                        return Err(CadError::InvalidParameter {
                            name: entity.clone(),
                            reason: "radius must be finite and positive".to_string(),
                        });
                    }
                    let r_var = rad_map
                        .get(entity)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(entity.clone()))?;
                    eqs.push(CompiledEquation::FixedCoord {
                        var: r_var,
                        target: *value,
                    });
                }
                Constraint2D::EqualLength { line1, line2 } => {
                    let (a1, b1) = line_map
                        .get(line1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line1.clone()))?;
                    let (a2, b2) = line_map
                        .get(line2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line2.clone()))?;
                    eqs.push(CompiledEquation::EqualLength {
                        l1: (a1, b1),
                        l2: (a2, b2),
                    });
                }
                Constraint2D::Perpendicular { line1, line2 } => {
                    let (a1, b1) = line_map
                        .get(line1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line1.clone()))?;
                    let (a2, b2) = line_map
                        .get(line2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line2.clone()))?;
                    eqs.push(CompiledEquation::Perpendicular {
                        l1: (a1, b1),
                        l2: (a2, b2),
                    });
                }
                Constraint2D::Parallel { line1, line2 } => {
                    let (a1, b1) = line_map
                        .get(line1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line1.clone()))?;
                    let (a2, b2) = line_map
                        .get(line2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line2.clone()))?;
                    eqs.push(CompiledEquation::Parallel {
                        l1: (a1, b1),
                        l2: (a2, b2),
                    });
                }
                Constraint2D::Angle {
                    line1,
                    line2,
                    angle_deg,
                } => {
                    if !angle_deg.is_finite() {
                        return Err(CadError::InvalidParameter {
                            name: "angle_deg".to_string(),
                            reason: "angle must be finite".to_string(),
                        });
                    }
                    let (a1, b1) = line_map
                        .get(line1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line1.clone()))?;
                    let (a2, b2) = line_map
                        .get(line2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line2.clone()))?;
                    eqs.push(CompiledEquation::Angle {
                        l1: (a1, b1),
                        l2: (a2, b2),
                        angle_rad: angle_deg.to_radians(),
                    });
                }
                Constraint2D::Symmetric { p1, p2, axis } => {
                    let a = pt_map
                        .get(p1)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p1.clone()))?;
                    let b = pt_map
                        .get(p2)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(p2.clone()))?;
                    let (ax0, ax1) = line_map
                        .get(axis)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(axis.clone()))?;
                    eqs.push(CompiledEquation::SymmetricMidpoint {
                        p1: a,
                        p2: b,
                        axis: (ax0, ax1),
                    });
                    eqs.push(CompiledEquation::Perpendicular {
                        l1: (a, b),
                        l2: (ax0, ax1),
                    });
                }
                Constraint2D::Tangent { line, circle } => {
                    let (la, lb) = line_map
                        .get(line)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(line.clone()))?;
                    let center = circle_center_map
                        .get(circle)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(circle.clone()))?;
                    let radius_var = rad_map
                        .get(circle)
                        .copied()
                        .ok_or_else(|| CadError::SketchEntityNotFound(circle.clone()))?;
                    eqs.push(CompiledEquation::LineTangentCircle {
                        line: (la, lb),
                        center,
                        radius_var,
                    });
                }
            }
        }

        let n = vars.len();
        let m = eqs.len();

        let mut lambda = 1e-9;
        let mut iterations = 0usize;

        if m > 0 && n > 0 {
            for iter in 0..max_iters {
                iterations = iter + 1;
                let (r, j) = eval_system(&eqs, &vars, n);
                let (cur_max, cur_sq) = residual_stats(&r);

                if cur_max <= tol {
                    break;
                }

                // Attempt damped Newton-Raphson / Levenberg-Marquardt step
                let mut accepted = false;
                for _attempt in 0..10 {
                    if let Some(dx) = compute_lm_step(&j, &r, n, m, lambda) {
                        let candidate: Vec<f64> =
                            vars.iter().zip(dx.iter()).map(|(v, d)| v + d).collect();
                        if candidate.iter().all(|v| v.is_finite()) {
                            let (r_new, _) = eval_system(&eqs, &candidate, n);
                            let (new_max, new_sq) = residual_stats(&r_new);
                            if new_sq < cur_sq || new_max < cur_max {
                                vars = candidate;
                                lambda = (lambda * 0.25).max(1e-13);
                                accepted = true;
                                break;
                            }
                        }
                    }
                    lambda = (lambda * 10.0).min(1e8);
                }

                if !accepted {
                    // Fallback: single-pass Gauss-Seidel / Kaczmarz constraint relaxation
                    let gs_improved = gauss_seidel_step(&eqs, &mut vars, n);
                    let (r_after, _) = eval_system(&eqs, &vars, n);
                    let (after_max, _) = residual_stats(&r_after);
                    lambda = 1e-6;
                    if !gs_improved && after_max >= cur_max - 1e-15 {
                        // Also try tiny deterministic perturbation if stuck on exact saddle
                        if iter < 4 {
                            for (idx, v) in vars.iter_mut().enumerate() {
                                *v += ((idx as f64) + 1.0) * 1e-4;
                            }
                        } else {
                            break;
                        }
                    }
                }
            }
        }

        // Compute final Jacobian rank & DOF status
        let (final_r, final_j) = eval_system(&eqs, &vars, n);
        let (max_res, final_sq) = residual_stats(&final_r);
        let rms_res = if m > 0 {
            (final_sq / (m as f64)).sqrt()
        } else {
            0.0
        };

        let rank = numerical_rank(&final_j, 1e-7);
        let dof = n.saturating_sub(rank);
        let redundant = m.saturating_sub(rank);
        let converged = max_res <= tol;

        let status = if !converged {
            DofStatus::Conflicting
        } else if redundant > 0 {
            DofStatus::OverConstrained
        } else if dof == 0 {
            DofStatus::FullyConstrained
        } else {
            DofStatus::UnderConstrained
        };

        if !converged {
            return Err(CadError::SketchDidNotConverge {
                iterations,
                residual: max_res,
            });
        }

        let mut solved_points = BTreeMap::new();
        for (id, &(ix, iy)) in &pt_map {
            let x = vars.get(ix).copied().unwrap_or(0.0);
            let y = vars.get(iy).copied().unwrap_or(0.0);
            solved_points.insert(id.clone(), Vec2(x, y));
        }

        let mut solved_radii = BTreeMap::new();
        for (id, &ir) in &rad_map {
            let r = vars.get(ir).copied().unwrap_or(0.0);
            solved_radii.insert(id.clone(), r);
        }

        Ok(SolvedSketch {
            converged,
            iterations,
            residual: max_res,
            rms_residual: rms_res,
            num_variables: n,
            num_equations: m,
            rank,
            dof,
            redundant_constraints: redundant,
            status,
            points: solved_points,
            radii: solved_radii,
            lines: all_lines,
            profile: self.profile.clone(),
        })
    }
}

/// Result of solving a 2D parametric sketch.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SolvedSketch {
    pub converged: bool,
    pub iterations: usize,
    pub residual: f64,
    pub rms_residual: f64,
    pub num_variables: usize,
    pub num_equations: usize,
    pub rank: usize,
    pub dof: usize,
    pub redundant_constraints: usize,
    pub status: DofStatus,
    pub points: BTreeMap<String, Vec2>,
    pub radii: BTreeMap<String, f64>,
    pub lines: Vec<(String, String)>,
    pub profile: Vec<String>,
}

impl SolvedSketch {
    /// Retrieve a solved point coordinate by ID.
    pub fn point(&self, id: &str) -> CadResult<Vec2> {
        self.points
            .get(id)
            .copied()
            .ok_or_else(|| CadError::SketchEntityNotFound(id.to_string()))
    }

    /// Retrieve a solved circle/arc radius by ID.
    pub fn radius(&self, id: &str) -> CadResult<f64> {
        self.radii
            .get(id)
            .copied()
            .ok_or_else(|| CadError::SketchEntityNotFound(id.to_string()))
    }

    /// Extract a closed 2D polygon from explicit `profile` point IDs or by walking
    /// connected sketch lines into a closed loop.
    pub fn to_polygon(&self) -> CadResult<Vec<Vec2>> {
        if !self.profile.is_empty() {
            let mut poly = Vec::with_capacity(self.profile.len());
            for pid in &self.profile {
                poly.push(self.point(pid)?);
            }
            return Ok(poly);
        }

        // Build adjacency from sketch lines
        if self.lines.is_empty() {
            return Err(CadError::InvalidProfile(
                "sketch has neither explicit profile nor lines".to_string(),
            ));
        }

        let mut adj: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for (a, b) in &self.lines {
            if a != b {
                adj.entry(a.clone()).or_default().insert(b.clone());
                adj.entry(b.clone()).or_default().insert(a.clone());
            }
        }

        let start = adj
            .keys()
            .next()
            .cloned()
            .ok_or_else(|| CadError::InvalidProfile("empty sketch line graph".to_string()))?;

        let mut visited: BTreeSet<String> = BTreeSet::new();
        let mut order: Vec<String> = Vec::new();
        let mut current = start.clone();
        let mut prev: Option<String> = None;

        loop {
            visited.insert(current.clone());
            order.push(current.clone());

            let neighbors = adj.get(&current).cloned().unwrap_or_default();
            let mut next_choice: Option<String> = None;
            for nb in &neighbors {
                if Some(nb) == prev.as_ref() {
                    continue;
                }
                if !visited.contains(nb) {
                    next_choice = Some(nb.clone());
                    break;
                }
            }

            match next_choice {
                Some(nxt) => {
                    prev = Some(current);
                    current = nxt;
                }
                None => {
                    // Check if closed back to start
                    if order.len() >= 3 && neighbors.contains(&start) {
                        break;
                    }
                    return Err(CadError::InvalidProfile(
                        "sketch lines do not form a closed polygon loop".to_string(),
                    ));
                }
            }
        }

        let mut poly = Vec::with_capacity(order.len());
        for pid in &order {
            poly.push(self.point(pid)?);
        }
        Ok(poly)
    }
}

#[derive(Debug, Clone)]
enum CompiledEquation {
    FixedCoord {
        var: usize,
        target: f64,
    },
    DiffCoord {
        var_a: usize,
        var_b: usize,
        target: f64,
    },
    Distance {
        p1: (usize, usize),
        p2: (usize, usize),
        value: f64,
    },
    PointOnCircle {
        center: (usize, usize),
        point: (usize, usize),
        radius_var: usize,
    },
    EqualLength {
        l1: ((usize, usize), (usize, usize)),
        l2: ((usize, usize), (usize, usize)),
    },
    Perpendicular {
        l1: ((usize, usize), (usize, usize)),
        l2: ((usize, usize), (usize, usize)),
    },
    Parallel {
        l1: ((usize, usize), (usize, usize)),
        l2: ((usize, usize), (usize, usize)),
    },
    Angle {
        l1: ((usize, usize), (usize, usize)),
        l2: ((usize, usize), (usize, usize)),
        angle_rad: f64,
    },
    SymmetricMidpoint {
        p1: (usize, usize),
        p2: (usize, usize),
        axis: ((usize, usize), (usize, usize)),
    },
    LineTangentCircle {
        line: ((usize, usize), (usize, usize)),
        center: (usize, usize),
        radius_var: usize,
    },
}

fn eval_equation(eq: &CompiledEquation, vars: &[f64], row: &mut [f64]) -> f64 {
    let get = |idx: usize| -> f64 { vars.get(idx).copied().unwrap_or(0.0) };
    let add_j = |row: &mut [f64], idx: usize, val: f64| {
        if let Some(cell) = row.get_mut(idx) {
            *cell += val;
        }
    };

    match eq {
        CompiledEquation::FixedCoord { var, target } => {
            add_j(row, *var, 1.0);
            get(*var) - *target
        }
        CompiledEquation::DiffCoord {
            var_a,
            var_b,
            target,
        } => {
            add_j(row, *var_a, 1.0);
            add_j(row, *var_b, -1.0);
            (get(*var_a) - get(*var_b)) - *target
        }
        CompiledEquation::Distance { p1, p2, value } => {
            let dx = get(p2.0) - get(p1.0);
            let dy = get(p2.1) - get(p1.1);
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 1e-12 {
                let gx = dx / dist;
                let gy = dy / dist;
                add_j(row, p1.0, -gx);
                add_j(row, p1.1, -gy);
                add_j(row, p2.0, gx);
                add_j(row, p2.1, gy);
                dist - *value
            } else {
                // Deterministic non-zero gradient when points coincide
                add_j(row, p1.0, -1.0);
                add_j(row, p2.0, 1.0);
                -*value
            }
        }
        CompiledEquation::PointOnCircle {
            center,
            point,
            radius_var,
        } => {
            let dx = get(point.0) - get(center.0);
            let dy = get(point.1) - get(center.1);
            let r = get(*radius_var);
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 1e-12 {
                let gx = dx / dist;
                let gy = dy / dist;
                add_j(row, center.0, -gx);
                add_j(row, center.1, -gy);
                add_j(row, point.0, gx);
                add_j(row, point.1, gy);
                add_j(row, *radius_var, -1.0);
                dist - r
            } else {
                add_j(row, center.0, -1.0);
                add_j(row, point.0, 1.0);
                add_j(row, *radius_var, -1.0);
                -r
            }
        }
        CompiledEquation::EqualLength { l1, l2 } => {
            let dx1 = get(l1.1 .0) - get(l1.0 .0);
            let dy1 = get(l1.1 .1) - get(l1.0 .1);
            let d1 = (dx1 * dx1 + dy1 * dy1).sqrt();

            let dx2 = get(l2.1 .0) - get(l2.0 .0);
            let dy2 = get(l2.1 .1) - get(l2.0 .1);
            let d2 = (dx2 * dx2 + dy2 * dy2).sqrt();

            if d1 > 1e-12 {
                add_j(row, l1.0 .0, -dx1 / d1);
                add_j(row, l1.0 .1, -dy1 / d1);
                add_j(row, l1.1 .0, dx1 / d1);
                add_j(row, l1.1 .1, dy1 / d1);
            } else {
                add_j(row, l1.0 .0, -1.0);
                add_j(row, l1.1 .0, 1.0);
            }

            if d2 > 1e-12 {
                add_j(row, l2.0 .0, dx2 / d2);
                add_j(row, l2.0 .1, dy2 / d2);
                add_j(row, l2.1 .0, -dx2 / d2);
                add_j(row, l2.1 .1, -dy2 / d2);
            } else {
                add_j(row, l2.0 .0, 1.0);
                add_j(row, l2.1 .0, -1.0);
            }

            d1 - d2
        }
        CompiledEquation::Perpendicular { l1, l2 } => {
            let dx1 = get(l1.1 .0) - get(l1.0 .0);
            let dy1 = get(l1.1 .1) - get(l1.0 .1);
            let dx2 = get(l2.1 .0) - get(l2.0 .0);
            let dy2 = get(l2.1 .1) - get(l2.0 .1);

            add_j(row, l1.0 .0, -dx2);
            add_j(row, l1.0 .1, -dy2);
            add_j(row, l1.1 .0, dx2);
            add_j(row, l1.1 .1, dy2);

            add_j(row, l2.0 .0, -dx1);
            add_j(row, l2.0 .1, -dy1);
            add_j(row, l2.1 .0, dx1);
            add_j(row, l2.1 .1, dy1);

            dx1 * dx2 + dy1 * dy2
        }
        CompiledEquation::Parallel { l1, l2 } => {
            let dx1 = get(l1.1 .0) - get(l1.0 .0);
            let dy1 = get(l1.1 .1) - get(l1.0 .1);
            let dx2 = get(l2.1 .0) - get(l2.0 .0);
            let dy2 = get(l2.1 .1) - get(l2.0 .1);

            add_j(row, l1.0 .0, -dy2);
            add_j(row, l1.0 .1, dx2);
            add_j(row, l1.1 .0, dy2);
            add_j(row, l1.1 .1, -dx2);

            add_j(row, l2.0 .0, dy1);
            add_j(row, l2.0 .1, -dx1);
            add_j(row, l2.1 .0, -dy1);
            add_j(row, l2.1 .1, dx1);

            dx1 * dy2 - dy1 * dx2
        }
        CompiledEquation::Angle { l1, l2, angle_rad } => {
            let ux = get(l1.1 .0) - get(l1.0 .0);
            let uy = get(l1.1 .1) - get(l1.0 .1);
            let vx = get(l2.1 .0) - get(l2.0 .0);
            let vy = get(l2.1 .1) - get(l2.0 .1);
            let len1 = (ux * ux + uy * uy).sqrt();
            let len2 = (vx * vx + vy * vy).sqrt();
            if len1 <= 1e-12 || len2 <= 1e-12 {
                return 0.0;
            }
            let uhx = ux / len1;
            let uhy = uy / len1;
            let vhx = vx / len2;
            let vhy = vy / len2;
            let c = angle_rad.cos();
            let s = angle_rad.sin();

            let f = (uhx * vhy - uhy * vhx) * c - (uhx * vhx + uhy * vhy) * s;

            let gux = c * vhy - s * vhx;
            let guy = -c * vhx - s * vhy;
            let df_dux = (gux - f * uhx) / len1;
            let df_duy = (guy - f * uhy) / len1;

            let gvx = -c * uhy - s * uhx;
            let gvy = c * uhx - s * uhy;
            let df_dvx = (gvx - f * vhx) / len2;
            let df_dvy = (gvy - f * vhy) / len2;

            add_j(row, l1.0 .0, -df_dux);
            add_j(row, l1.0 .1, -df_duy);
            add_j(row, l1.1 .0, df_dux);
            add_j(row, l1.1 .1, df_duy);

            add_j(row, l2.0 .0, -df_dvx);
            add_j(row, l2.0 .1, -df_dvy);
            add_j(row, l2.1 .0, df_dvx);
            add_j(row, l2.1 .1, df_dvy);

            f
        }
        CompiledEquation::SymmetricMidpoint { p1, p2, axis } => {
            let x1 = get(p1.0);
            let y1 = get(p1.1);
            let x2 = get(p2.0);
            let y2 = get(p2.1);
            let xa = get(axis.0 .0);
            let ya = get(axis.0 .1);
            let xb = get(axis.1 .0);
            let yb = get(axis.1 .1);

            let dx = xb - xa;
            let dy = yb - ya;
            let mx = 0.5 * (x1 + x2) - xa;
            let my = 0.5 * (y1 + y2) - ya;

            add_j(row, p1.0, 0.5 * dy);
            add_j(row, p1.1, -0.5 * dx);
            add_j(row, p2.0, 0.5 * dy);
            add_j(row, p2.1, -0.5 * dx);
            add_j(row, axis.0 .0, my - dy);
            add_j(row, axis.0 .1, dx - mx);
            add_j(row, axis.1 .0, -my);
            add_j(row, axis.1 .1, mx);

            mx * dy - my * dx
        }
        CompiledEquation::LineTangentCircle {
            line,
            center,
            radius_var,
        } => {
            let xa = get(line.0 .0);
            let ya = get(line.0 .1);
            let xb = get(line.1 .0);
            let yb = get(line.1 .1);
            let xc = get(center.0);
            let yc = get(center.1);
            let r = get(*radius_var);

            let dx = xb - xa;
            let dy = yb - ya;
            let len_sq = dx * dx + dy * dy;
            let len = len_sq.sqrt();
            if len <= 1e-12 {
                add_j(row, *radius_var, -1.0);
                return -r;
            }
            let wx = xc - xa;
            let wy = yc - ya;
            let h = (wx * dy - wy * dx) / len;
            let sign = if h >= 0.0 { 1.0 } else { -1.0 };

            let dh_dxc = dy / len;
            let dh_dyc = -dx / len;
            let dh_dxa = (-dy + wy) / len + (h / len_sq) * dx;
            let dh_dya = (dx - wx) / len + (h / len_sq) * dy;
            let dh_dxb = (-wy) / len - (h / len_sq) * dx;
            let dh_dyb = (wx) / len - (h / len_sq) * dy;

            add_j(row, center.0, sign * dh_dxc);
            add_j(row, center.1, sign * dh_dyc);
            add_j(row, line.0 .0, sign * dh_dxa);
            add_j(row, line.0 .1, sign * dh_dya);
            add_j(row, line.1 .0, sign * dh_dxb);
            add_j(row, line.1 .1, sign * dh_dyb);
            add_j(row, *radius_var, -1.0);

            sign * h - r
        }
    }
}

fn eval_system(eqs: &[CompiledEquation], vars: &[f64], n: usize) -> (Vec<f64>, Vec<Vec<f64>>) {
    let mut r = Vec::with_capacity(eqs.len());
    let mut j = Vec::with_capacity(eqs.len());
    for eq in eqs {
        let mut row = vec![0.0; n];
        let val = eval_equation(eq, vars, &mut row);
        r.push(val);
        j.push(row);
    }
    (r, j)
}

fn residual_stats(r: &[f64]) -> (f64, f64) {
    let mut max_abs = 0.0f64;
    let mut sum_sq = 0.0f64;
    for &v in r {
        let av = v.abs();
        if av > max_abs {
            max_abs = av;
        }
        sum_sq += v * v;
    }
    (max_abs, sum_sq)
}

/// Damped Gauss-Newton / minimum-norm Newton-Raphson step.
fn compute_lm_step(j: &[Vec<f64>], r: &[f64], n: usize, m: usize, lambda: f64) -> Option<Vec<f64>> {
    if m <= n {
        // Under-constrained or square: solve (J J^T + lambda I) y = -r, dx = J^T y
        let mut jjt = vec![vec![0.0; m]; m];
        for i in 0..m {
            let ri = j.get(i)?;
            for k in i..m {
                let rk = j.get(k)?;
                let mut dot = 0.0;
                for (a, b) in ri.iter().zip(rk.iter()) {
                    dot += a * b;
                }
                if let Some(cell) = jjt.get_mut(i).and_then(|row| row.get_mut(k)) {
                    *cell = dot;
                }
                if let Some(cell) = jjt.get_mut(k).and_then(|row| row.get_mut(i)) {
                    *cell = dot;
                }
            }
            if let Some(diag) = jjt.get_mut(i).and_then(|row| row.get_mut(i)) {
                *diag += lambda;
            }
        }
        let neg_r: Vec<f64> = r.iter().map(|v| -v).collect();
        let y = solve_linear_system(&jjt, &neg_r)?;

        let mut dx = vec![0.0; n];
        for (row, &yi) in j.iter().zip(y.iter()) {
            for (d, &jik) in dx.iter_mut().zip(row.iter()) {
                *d += jik * yi;
            }
        }
        Some(dx)
    } else {
        // Over-constrained: solve (J^T J + lambda I) dx = -J^T r
        let mut jtj = vec![vec![0.0; n]; n];
        let mut rhs = vec![0.0; n];
        for (row, &ri) in j.iter().zip(r.iter()) {
            for (a, &ja) in row.iter().enumerate() {
                if let Some(slot) = rhs.get_mut(a) {
                    *slot -= ja * ri;
                }
                if ja == 0.0 {
                    continue;
                }
                for (b, &jb) in row.iter().enumerate().skip(a) {
                    if let Some(cell) = jtj.get_mut(a).and_then(|r_a| r_a.get_mut(b)) {
                        *cell += ja * jb;
                    }
                }
            }
        }
        for a in 0..n {
            for b in (a + 1)..n {
                let val = jtj
                    .get(a)
                    .and_then(|row| row.get(b))
                    .copied()
                    .unwrap_or(0.0);
                if let Some(cell) = jtj.get_mut(b).and_then(|row| row.get_mut(a)) {
                    *cell = val;
                }
            }
            if let Some(diag) = jtj.get_mut(a).and_then(|row| row.get_mut(a)) {
                *diag += lambda;
            }
        }
        solve_linear_system(&jtj, &rhs)
    }
}

/// Nonlinear Gauss-Seidel (Kaczmarz row projection) pass to escape local saddles.
fn gauss_seidel_step(eqs: &[CompiledEquation], vars: &mut [f64], n: usize) -> bool {
    let mut moved = false;
    for eq in eqs {
        let mut row = vec![0.0; n];
        let r = eval_equation(eq, vars, &mut row);
        let norm_sq: f64 = row.iter().map(|g| g * g).sum();
        if norm_sq > 1e-14 && r.abs() > 1e-14 {
            let alpha = 0.8 * r / norm_sq;
            for (v, &g) in vars.iter_mut().zip(row.iter()) {
                let delta = alpha * g;
                if delta.is_finite() {
                    *v -= delta;
                }
            }
            moved = true;
        }
    }
    moved
}
