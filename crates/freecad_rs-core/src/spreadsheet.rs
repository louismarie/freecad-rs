use crate::error::{CadError, CadResult};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{E, PI, TAU};

/// Maximum nesting depth for parenthesized expressions and function calls (stack-overflow guard).
pub const MAX_EXPR_DEPTH: usize = 64;

/// Maximum length in bytes of a single expression string (DoS guard).
pub const MAX_EXPR_LENGTH: usize = 16_384;

/// Numeric value or arithmetic expression referencing document parameters, Spreadsheet cells,
/// or VarSet properties, with FreeCAD-compatible functions and unit conversions.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(untagged)]
pub enum ExprValue {
    Number(f64),
    Expr(String),
}

impl Default for ExprValue {
    fn default() -> Self {
        Self::Number(0.0)
    }
}

impl From<f64> for ExprValue {
    fn from(v: f64) -> Self {
        Self::Number(v)
    }
}

impl From<usize> for ExprValue {
    fn from(v: usize) -> Self {
        Self::Number(v as f64)
    }
}

impl From<i64> for ExprValue {
    fn from(v: i64) -> Self {
        Self::Number(v as f64)
    }
}

impl From<&str> for ExprValue {
    fn from(s: &str) -> Self {
        Self::Expr(s.to_string())
    }
}

impl From<String> for ExprValue {
    fn from(s: String) -> Self {
        Self::Expr(s)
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

    /// Evaluate as a positive integer count (e.g. pattern occurrences).
    pub fn eval_positive_usize(
        &self,
        name: &str,
        params: &BTreeMap<String, f64>,
    ) -> CadResult<usize> {
        let v = self.eval(params)?;
        if !v.is_finite() || v < 1.0 || v > 100_000.0 {
            return Err(CadError::InvalidParameter {
                name: name.to_string(),
                reason: format!("count expression evaluated to invalid value {v}"),
            });
        }
        let rounded = v.round();
        if (v - rounded).abs() > 1e-6 {
            return Err(CadError::InvalidParameter {
                name: name.to_string(),
                reason: format!("count expression must evaluate to an integer, got {v}"),
            });
        }
        Ok(rounded as usize)
    }

    /// Collect all parameter identifiers referenced by this expression.
    pub fn referenced_params(&self) -> BTreeSet<String> {
        match self {
            ExprValue::Number(_) => BTreeSet::new(),
            ExprValue::Expr(s) => collect_expr_identifiers(s),
        }
    }
}

/// Convert a recognized postfix unit token to its multiplier into base CAD units:
/// - Length base unit: millimeters (`mm` = 1, `cm` = 10, `m` = 1000, `in`/`inch` = 25.4, `ft` = 304.8)
/// - Angle base unit: radians (`rad` = 1, `deg` = PI / 180)
pub fn unit_multiplier(unit: &str) -> Option<f64> {
    match unit.to_ascii_lowercase().as_str() {
        "mm" => Some(1.0),
        "cm" => Some(10.0),
        "m" => Some(1000.0),
        "in" | "inch" => Some(25.4),
        "ft" => Some(304.8),
        "deg" => Some(PI / 180.0),
        "rad" => Some(1.0),
        _ => None,
    }
}

/// Recursive-descent arithmetic expression evaluator with FreeCAD-compatible functions,
/// Spreadsheet/VarSet qualified identifiers (`Spreadsheet.length`, `<<Params>>.B2`),
/// and unit conversions (`mm`, `cm`, `m`, `in`, `deg`, `rad`).
pub fn eval_expression(expr: &str, params: &BTreeMap<String, f64>) -> CadResult<f64> {
    if expr.len() > MAX_EXPR_LENGTH {
        return Err(CadError::ExpressionError {
            expr: expr.chars().take(64).collect(),
            reason: format!("expression length exceeds limit of {MAX_EXPR_LENGTH} bytes"),
        });
    }
    let trimmed = expr.trim();
    let formula = trimmed.strip_prefix('=').unwrap_or(trimmed).trim();
    if formula.is_empty() {
        return Err(CadError::ExpressionError {
            expr: expr.to_string(),
            reason: "empty expression".to_string(),
        });
    }
    let tokens = tokenize_expr(formula)?;
    let mut parser = ExprParser {
        expr,
        tokens: &tokens,
        pos: 0,
        depth: 0,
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

/// Extract parameter identifiers (excluding built-in constants, functions, and postfix units)
/// from an expression.
pub fn collect_expr_identifiers(expr: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    if expr.len() > MAX_EXPR_LENGTH {
        return out;
    }
    let trimmed = expr.trim();
    let formula = trimmed.strip_prefix('=').unwrap_or(trimmed).trim();
    let Ok(tokens) = tokenize_expr(formula) else {
        return out;
    };
    for (i, tok) in tokens.iter().enumerate() {
        if let Token::Ident(name) = tok {
            let is_call = matches!(tokens.get(i + 1), Some(Token::LParen));
            if is_call {
                continue;
            }
            // If immediately preceded by a number or `)` and it's a recognized unit suffix,
            // it acts as a postfix unit conversion rather than a parameter identifier.
            let prev_is_value =
                i > 0 && matches!(tokens.get(i - 1), Some(Token::Num(_)) | Some(Token::RParen));
            if prev_is_value && unit_multiplier(name).is_some() {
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
    Percent,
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
            '%' => {
                tokens.push(Token::Percent);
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
            // FreeCAD label reference syntax: `<<SheetLabel>>.prop` -> `SheetLabel.prop`
            '<' if chars.get(i + 1) == Some(&'<') => {
                i += 2;
                let label_start = i;
                let mut closed = false;
                while i + 1 < chars.len() {
                    if chars.get(i) == Some(&'>') && chars.get(i + 1) == Some(&'>') {
                        closed = true;
                        break;
                    }
                    i += 1;
                }
                if !closed {
                    return Err(CadError::ExpressionError {
                        expr: expr.to_string(),
                        reason: "unterminated `<<...>>` reference".to_string(),
                    });
                }
                let label: String = chars.get(label_start..i).unwrap_or(&[]).iter().collect();
                let label = label.trim();
                if label.is_empty() {
                    return Err(CadError::ExpressionError {
                        expr: expr.to_string(),
                        reason: "empty `<<>>` object label".to_string(),
                    });
                }
                i += 2; // skip `>>`
                if chars.get(i) != Some(&'.') {
                    return Err(CadError::ExpressionError {
                        expr: expr.to_string(),
                        reason: format!("expected `.property` after `<<{label}>>`"),
                    });
                }
                i += 1; // skip `.`
                let prop_start = i;
                while let Some(&d) = chars.get(i) {
                    if d.is_ascii_alphanumeric() || d == '_' || d == '.' {
                        i += 1;
                    } else {
                        break;
                    }
                }
                let prop: String = chars.get(prop_start..i).unwrap_or(&[]).iter().collect();
                if prop.is_empty() {
                    return Err(CadError::ExpressionError {
                        expr: expr.to_string(),
                        reason: format!("missing property name after `<<{label}>>.`"),
                    });
                }
                tokens.push(Token::Ident(format!("{label}.{prop}")));
            }
            c if c.is_ascii_digit() || c == '.' => {
                let start = i;
                let mut saw_dot = c == '.';
                i += 1;
                while let Some(&d) = chars.get(i) {
                    if d.is_ascii_digit() {
                        i += 1;
                    } else if d == '.' && !saw_dot {
                        saw_dot = true;
                        i += 1;
                    } else if (d == 'e' || d == 'E') && i > start {
                        let next_is_digit = chars
                            .get(i + 1)
                            .map(|c| c.is_ascii_digit())
                            .unwrap_or(false);
                        let next_is_signed_digit = matches!(chars.get(i + 1), Some('+' | '-'))
                            && chars
                                .get(i + 2)
                                .map(|c| c.is_ascii_digit())
                                .unwrap_or(false);
                        if next_is_digit {
                            i += 2;
                            while chars.get(i).map(|c| c.is_ascii_digit()).unwrap_or(false) {
                                i += 1;
                            }
                        } else if next_is_signed_digit {
                            i += 3;
                            while chars.get(i).map(|c| c.is_ascii_digit()).unwrap_or(false) {
                                i += 1;
                            }
                        }
                        break;
                    } else {
                        break;
                    }
                }
                let slice: String = chars.get(start..i).unwrap_or(&[]).iter().collect();
                let num: f64 = slice.parse().map_err(|_| CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!("invalid number literal `{slice}`"),
                })?;
                if !num.is_finite() {
                    return Err(CadError::ExpressionError {
                        expr: expr.to_string(),
                        reason: format!("non-finite number literal `{slice}`"),
                    });
                }
                tokens.push(Token::Num(num));
            }
            c if c.is_ascii_alphabetic() || c == '_' => {
                let start = i;
                while let Some(&d) = chars.get(i) {
                    if d.is_ascii_alphanumeric() || d == '_' || d == '.' {
                        i += 1;
                    } else {
                        break;
                    }
                }
                let ident: String = chars.get(start..i).unwrap_or(&[]).iter().collect();
                if ident.ends_with('.') || ident.contains("..") {
                    return Err(CadError::ExpressionError {
                        expr: expr.to_string(),
                        reason: format!("malformed qualified identifier `{ident}`"),
                    });
                }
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
    depth: usize,
    params: &'a BTreeMap<String, f64>,
}

impl<'a> ExprParser<'a> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.pos)
    }

    fn enter_depth(&mut self) -> CadResult<()> {
        self.depth += 1;
        if self.depth > MAX_EXPR_DEPTH {
            return Err(CadError::ExpressionError {
                expr: self.expr.chars().take(64).collect(),
                reason: format!("expression nesting depth exceeds limit of {MAX_EXPR_DEPTH}"),
            });
        }
        Ok(())
    }

    fn exit_depth(&mut self) {
        self.depth = self.depth.saturating_sub(1);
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
                Token::Percent => {
                    self.pos += 1;
                    let rhs = self.parse_power()?;
                    if rhs.abs() <= 1e-15 {
                        return Err(CadError::ExpressionError {
                            expr: self.expr.to_string(),
                            reason: "modulo by zero".to_string(),
                        });
                    }
                    lhs %= rhs;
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
            self.enter_depth()?;
            let res = self.parse_power();
            self.exit_depth();
            let exp = res?;
            Ok(base.powf(exp))
        } else {
            Ok(base)
        }
    }

    fn parse_unary(&mut self) -> CadResult<f64> {
        match self.peek() {
            Some(Token::Plus) => {
                self.pos += 1;
                self.enter_depth()?;
                let res = self.parse_unary();
                self.exit_depth();
                res
            }
            Some(Token::Minus) => {
                self.pos += 1;
                self.enter_depth()?;
                let res = self.parse_unary();
                self.exit_depth();
                Ok(-res?)
            }
            _ => self.parse_primary(),
        }
    }

    fn apply_optional_postfix_unit(&mut self, value: f64) -> f64 {
        if let Some(Token::Ident(unit_name)) = self.peek() {
            // Only treat as postfix unit if NOT followed by `(` (function call)
            let followed_by_lparen = matches!(self.tokens.get(self.pos + 1), Some(Token::LParen));
            if !followed_by_lparen {
                if let Some(mult) = unit_multiplier(unit_name) {
                    self.pos += 1;
                    return value * mult;
                }
            }
        }
        value
    }

    fn parse_primary(&mut self) -> CadResult<f64> {
        match self.peek().cloned() {
            Some(Token::Num(v)) => {
                self.pos += 1;
                Ok(self.apply_optional_postfix_unit(v))
            }
            Some(Token::LParen) => {
                self.pos += 1;
                self.enter_depth()?;
                let v = self.parse_expr();
                self.exit_depth();
                let v = v?;
                if !matches!(self.peek(), Some(Token::RParen)) {
                    return Err(CadError::ExpressionError {
                        expr: self.expr.to_string(),
                        reason: "missing closing `)`".to_string(),
                    });
                }
                self.pos += 1;
                Ok(self.apply_optional_postfix_unit(v))
            }
            Some(Token::Ident(name)) => {
                self.pos += 1;
                if matches!(self.peek(), Some(Token::LParen)) {
                    self.pos += 1;
                    self.enter_depth()?;
                    let mut args = Vec::new();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        loop {
                            let arg = self.parse_expr();
                            match arg {
                                Ok(v) => args.push(v),
                                Err(e) => {
                                    self.exit_depth();
                                    return Err(e);
                                }
                            }
                            if matches!(self.peek(), Some(Token::Comma)) {
                                self.pos += 1;
                            } else {
                                break;
                            }
                        }
                    }
                    self.exit_depth();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        return Err(CadError::ExpressionError {
                            expr: self.expr.to_string(),
                            reason: format!("missing `)` after function `{name}`"),
                        });
                    }
                    self.pos += 1;
                    let val = eval_builtin_fn(self.expr, &name, &args)?;
                    Ok(self.apply_optional_postfix_unit(val))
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
        "asin" => {
            require_arity(1)?;
            let a = args.first().copied().unwrap_or(0.0);
            if !(-1.0..=1.0).contains(&a) {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!("asin domain error for {a}"),
                });
            }
            Ok(a.asin())
        }
        "acos" => {
            require_arity(1)?;
            let a = args.first().copied().unwrap_or(0.0);
            if !(-1.0..=1.0).contains(&a) {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!("acos domain error for {a}"),
                });
            }
            Ok(a.acos())
        }
        "atan" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).atan())
        }
        "atan2" => {
            require_arity(2)?;
            let y = args.first().copied().unwrap_or(0.0);
            let x = args.get(1).copied().unwrap_or(0.0);
            Ok(y.atan2(x))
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
        "floor" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).floor())
        }
        "ceil" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).ceil())
        }
        "round" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).round())
        }
        "exp" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).exp())
        }
        "ln" | "log" => {
            require_arity(1)?;
            let a = args.first().copied().unwrap_or(0.0);
            if a <= 0.0 {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: "logarithm of non-positive value".to_string(),
                });
            }
            Ok(a.ln())
        }
        "pow" => {
            require_arity(2)?;
            let a = args.first().copied().unwrap_or(0.0);
            let b = args.get(1).copied().unwrap_or(0.0);
            Ok(a.powf(b))
        }
        "deg" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).to_degrees())
        }
        "rad" => {
            require_arity(1)?;
            Ok(args.first().copied().unwrap_or(0.0).to_radians())
        }
        "min" => {
            if args.len() < 2 {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!(
                        "function `min` expects at least 2 arguments, got {}",
                        args.len()
                    ),
                });
            }
            let mut acc = args.first().copied().unwrap_or(0.0);
            for &v in args.iter().skip(1) {
                acc = acc.min(v);
            }
            Ok(acc)
        }
        "max" => {
            if args.len() < 2 {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!(
                        "function `max` expects at least 2 arguments, got {}",
                        args.len()
                    ),
                });
            }
            let mut acc = args.first().copied().unwrap_or(0.0);
            for &v in args.iter().skip(1) {
                acc = acc.max(v);
            }
            Ok(acc)
        }
        "clamp" => {
            require_arity(3)?;
            let x = args.first().copied().unwrap_or(0.0);
            let lo = args.get(1).copied().unwrap_or(0.0);
            let hi = args.get(2).copied().unwrap_or(0.0);
            if lo > hi {
                return Err(CadError::ExpressionError {
                    expr: expr.to_string(),
                    reason: format!("clamp bounds invalid: {lo} > {hi}"),
                });
            }
            Ok(x.clamp(lo, hi))
        }
        _ => Err(CadError::ExpressionError {
            expr: expr.to_string(),
            reason: format!("unknown function `{name}`"),
        }),
    }
}

/// Single cell inside a FreeCAD-compatible parametric `Spreadsheet`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SpreadsheetCell {
    pub value: ExprValue,
    #[serde(default)]
    pub alias: Option<String>,
    #[serde(default)]
    pub unit: Option<String>,
}

/// FreeCAD `Spreadsheet::Sheet` table supporting cell formulas (`=B1 * 2 + 5 mm`),
/// cell aliases (`length`, `wall_thickness`), qualified references (`Spreadsheet.length`,
/// `<<Spreadsheet>>.B2`), and topological cycle detection.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Spreadsheet {
    #[serde(default = "default_sheet_name")]
    pub name: String,
    #[serde(default)]
    pub cells: BTreeMap<String, SpreadsheetCell>,
    #[serde(default)]
    pub aliases: BTreeMap<String, String>,
}

fn default_sheet_name() -> String {
    "Spreadsheet".to_string()
}

impl Default for Spreadsheet {
    fn default() -> Self {
        Self::new("Spreadsheet")
    }
}

impl Spreadsheet {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            cells: BTreeMap::new(),
            aliases: BTreeMap::new(),
        }
    }

    /// Set a cell's expression/value and optional alias and unit.
    pub fn set_cell(
        &mut self,
        cell_ref: impl Into<String>,
        value: impl Into<ExprValue>,
        alias: Option<impl Into<String>>,
    ) -> &mut Self {
        let cell_ref = cell_ref.into();
        let alias_str = alias.map(Into::into);
        if let Some(ref al) = alias_str {
            self.aliases.insert(al.clone(), cell_ref.clone());
        }
        self.cells.insert(
            cell_ref,
            SpreadsheetCell {
                value: value.into(),
                alias: alias_str,
                unit: None,
            },
        );
        self
    }

    /// Set a cell with an explicit display/conversion unit (`mm`, `cm`, `m`, `in`, `deg`, `rad`).
    pub fn set_cell_with_unit(
        &mut self,
        cell_ref: impl Into<String>,
        value: impl Into<ExprValue>,
        alias: Option<impl Into<String>>,
        unit: impl Into<String>,
    ) -> &mut Self {
        let cell_ref = cell_ref.into();
        let alias_str = alias.map(Into::into);
        if let Some(ref al) = alias_str {
            self.aliases.insert(al.clone(), cell_ref.clone());
        }
        self.cells.insert(
            cell_ref,
            SpreadsheetCell {
                value: value.into(),
                alias: alias_str,
                unit: Some(unit.into()),
            },
        );
        self
    }

    /// Bind an alias name to an existing cell reference (e.g. `"length"` -> `"B1"`).
    pub fn set_alias(
        &mut self,
        alias: impl Into<String>,
        cell_ref: impl Into<String>,
    ) -> &mut Self {
        let alias = alias.into();
        let cell_ref = cell_ref.into();
        if let Some(cell) = self.cells.get_mut(&cell_ref) {
            cell.alias = Some(alias.clone());
        }
        self.aliases.insert(alias, cell_ref);
        self
    }

    /// Rewrite unqualified references to cells/aliases of THIS spreadsheet into qualified
    /// `SheetName.CellRef` references so multiple sheets never collide.
    fn qualify_cell_expr(&self, cell: &SpreadsheetCell) -> ExprValue {
        let raw_expr = match &cell.value {
            ExprValue::Number(n) => {
                if let Some(ref u) = cell.unit {
                    if let Some(m) = unit_multiplier(u) {
                        return ExprValue::Number(n * m);
                    }
                }
                return ExprValue::Number(*n);
            }
            ExprValue::Expr(s) => s.clone(),
        };
        let base = if let Some(ref u) = cell.unit {
            let trimmed = raw_expr.trim().strip_prefix('=').unwrap_or(raw_expr.trim());
            format!("({trimmed}) {u}")
        } else {
            raw_expr
        };
        ExprValue::Expr(base)
    }

    /// Export all cells and aliases of this spreadsheet into a flat parameter expression map
    /// (both `Sheet.Cell`, `Sheet.Alias`, and direct `Alias` keys) for unified DAG resolution.
    pub fn export_parameter_entries(&self) -> BTreeMap<String, ExprValue> {
        let mut out = BTreeMap::new();
        // Collect full alias -> cell map from both `aliases` and inline `cell.alias`
        let mut alias_to_cell: BTreeMap<String, String> = self.aliases.clone();
        for (cell_ref, cell) in &self.cells {
            if let Some(ref al) = cell.alias {
                alias_to_cell.insert(al.clone(), cell_ref.clone());
            }
        }

        // Resolve bare cell references (like `B1`) inside this sheet by rewriting them
        // to `SheetName.B1` if `B1` is a cell of this sheet.
        for (cell_ref, cell) in &self.cells {
            let qkey = format!("{}.{cell_ref}", self.name);
            let expr = self.qualify_cell_expr(cell);
            let rewritten = rewrite_local_cell_refs(&expr, &self.name, &self.cells, &alias_to_cell);
            out.insert(qkey.clone(), rewritten);
            // Also allow bare cell ref `B1` if not shadowing another sheet
            out.entry(cell_ref.clone())
                .or_insert_with(|| ExprValue::Expr(qkey));
        }

        for (alias, cell_ref) in &alias_to_cell {
            let target = format!("{}.{cell_ref}", self.name);
            out.insert(
                format!("{}.{alias}", self.name),
                ExprValue::Expr(target.clone()),
            );
            out.insert(alias.clone(), ExprValue::Expr(target));
        }

        out
    }

    /// Resolve this spreadsheet standalone (with optional external parameter map) and exact
    /// cycle detection (`A -> B -> A` returns `CadError::CycleDetected`).
    pub fn resolve(&self, external: &BTreeMap<String, f64>) -> CadResult<BTreeMap<String, f64>> {
        let mut combined: BTreeMap<String, ExprValue> = external
            .iter()
            .map(|(k, &v)| (k.clone(), ExprValue::Number(v)))
            .collect();
        for (k, v) in self.export_parameter_entries() {
            combined.insert(k, v);
        }
        resolve_parameter_graph(&combined)
    }
}

/// FreeCAD 1.0+ `App::VarSet` — typed parametric variable container whose properties can
/// reference each other or Spreadsheet cells via expressions.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct VarSet {
    #[serde(default = "default_varset_name")]
    pub name: String,
    #[serde(default)]
    pub properties: BTreeMap<String, ExprValue>,
}

fn default_varset_name() -> String {
    "VarSet".to_string()
}

impl Default for VarSet {
    fn default() -> Self {
        Self::new("VarSet")
    }
}

impl VarSet {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            properties: BTreeMap::new(),
        }
    }

    pub fn set(&mut self, prop: impl Into<String>, value: impl Into<ExprValue>) -> &mut Self {
        self.properties.insert(prop.into(), value.into());
        self
    }

    /// Export properties as both `VarSetName.prop` and unqualified `prop`.
    pub fn export_parameter_entries(&self) -> BTreeMap<String, ExprValue> {
        let mut out = BTreeMap::new();
        for (prop, expr) in &self.properties {
            let qkey = format!("{}.{prop}", self.name);
            out.insert(qkey.clone(), expr.clone());
            out.insert(prop.clone(), ExprValue::Expr(qkey));
        }
        out
    }
}

/// Rewrite unqualified local cell/alias tokens inside a sheet formula to `Sheet.Cell`
/// so cross-sheet references remain unambiguous.
fn rewrite_local_cell_refs(
    expr: &ExprValue,
    sheet_name: &str,
    cells: &BTreeMap<String, SpreadsheetCell>,
    aliases: &BTreeMap<String, String>,
) -> ExprValue {
    let ExprValue::Expr(raw) = expr else {
        return expr.clone();
    };
    let trimmed = raw.trim().strip_prefix('=').unwrap_or(raw.trim());
    let chars: Vec<char> = trimmed.chars().collect();
    let mut out = String::with_capacity(trimmed.len() + 16);
    let mut i = 0usize;

    while let Some(&ch) = chars.get(i) {
        if ch == '<' && chars.get(i + 1) == Some(&'<') {
            // Copy `<<Label>>.prop` verbatim
            out.push('<');
            out.push('<');
            i += 2;
            while i < chars.len() {
                if let Some(&c) = chars.get(i) {
                    out.push(c);
                    i += 1;
                    if c == '>' && chars.get(i) == Some(&'>') {
                        out.push('>');
                        i += 1;
                        break;
                    }
                }
            }
            continue;
        }
        if ch.is_ascii_alphabetic() || ch == '_' {
            let start = i;
            while let Some(&d) = chars.get(i) {
                if d.is_ascii_alphanumeric() || d == '_' || d == '.' {
                    i += 1;
                } else {
                    break;
                }
            }
            let ident: String = chars.get(start..i).unwrap_or(&[]).iter().collect();
            let next_is_lparen = chars
                .get(i..)
                .and_then(|rest| rest.iter().find(|c| !c.is_whitespace()))
                == Some(&'(');
            let prev_non_ws = out.chars().rev().find(|c| !c.is_whitespace());
            let prev_is_val = matches!(prev_non_ws, Some('0'..='9' | ')'));

            if !next_is_lparen
                && !(prev_is_val && unit_multiplier(&ident).is_some())
                && !ident.contains('.')
            {
                if cells.contains_key(&ident) {
                    out.push_str(&format!("{sheet_name}.{ident}"));
                    continue;
                }
                if let Some(target_cell) = aliases.get(&ident) {
                    out.push_str(&format!("{sheet_name}.{target_cell}"));
                    continue;
                }
            }
            out.push_str(&ident);
        } else {
            out.push(ch);
            i += 1;
        }
    }

    ExprValue::Expr(out)
}

/// Resolve a unified parameter dependency graph (Document parameters + Spreadsheets + VarSets)
/// in deterministic topological order with exact cycle detection (`A -> B -> A` returns `CycleDetected`).
pub fn resolve_parameter_graph(
    params: &BTreeMap<String, ExprValue>,
) -> CadResult<BTreeMap<String, f64>> {
    let mut in_deg: BTreeMap<String, usize> = BTreeMap::new();
    let mut dependents: BTreeMap<String, Vec<String>> = BTreeMap::new();

    for (name, expr) in params {
        let refs = expr.referenced_params();
        let mut deg = 0usize;
        for r in refs {
            if !params.contains_key(&r) {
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
        if let Some(expr) = params.get(&cur) {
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

    if resolved.len() != params.len() {
        let cycle_nodes: Vec<String> = params
            .keys()
            .filter(|k| !resolved.contains_key(*k))
            .cloned()
            .collect();
        return Err(CadError::CycleDetected(cycle_nodes));
    }

    Ok(resolved)
}
