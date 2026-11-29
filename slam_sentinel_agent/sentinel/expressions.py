"""Safe evaluation of knowledge-base detection rules over a metrics dict.

Allowed: numbers, metric names, and/or/not, comparisons, + - * /, abs/min/max,
and has(name) to test that a metric exists. Anything else is rejected, so a rule file
cannot execute code. A rule that references a missing metric evaluates to False.
"""

from __future__ import annotations

import ast
import operator
from typing import Any

_BINOPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv}
_CMPOPS = {
    ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge,
    ast.Eq: operator.eq, ast.NotEq: operator.ne,
}
_FUNCS = {"abs": abs, "min": min, "max": max}


class MissingMetric(Exception):
    pass


class RuleError(ValueError):
    pass


def _eval(node: ast.AST, metrics: dict[str, Any]) -> Any:
    if isinstance(node, ast.Expression):
        return _eval(node.body, metrics)
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float, bool)):
        return node.value
    if isinstance(node, ast.Name):
        value = metrics.get(node.id)
        if value is None or isinstance(value, (dict, list, str)):
            raise MissingMetric(node.id)
        return value
    if isinstance(node, ast.BoolOp):
        if isinstance(node.op, ast.And):
            return all(_eval(v, metrics) for v in node.values)
        return any(_safe(v, metrics) for v in node.values)
    if isinstance(node, ast.UnaryOp):
        if isinstance(node.op, ast.Not):
            return not _eval(node.operand, metrics)
        if isinstance(node.op, ast.USub):
            return -_eval(node.operand, metrics)
    if isinstance(node, ast.BinOp) and type(node.op) in _BINOPS:
        left, right = _eval(node.left, metrics), _eval(node.right, metrics)
        if isinstance(node.op, ast.Div) and right == 0:
            raise MissingMetric("division by zero")
        return _BINOPS[type(node.op)](left, right)
    if isinstance(node, ast.Compare):
        left = _eval(node.left, metrics)
        for op, comparator in zip(node.ops, node.comparators):
            if type(op) not in _CMPOPS:
                raise RuleError(f"operator not allowed: {type(op).__name__}")
            right = _eval(comparator, metrics)
            if not _CMPOPS[type(op)](left, right):
                return False
            left = right
        return True
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and not node.keywords:
        if node.func.id == "has" and len(node.args) == 1 and isinstance(node.args[0], ast.Name):
            value = metrics.get(node.args[0].id)
            return value is not None and not isinstance(value, (dict, list, str))
        if node.func.id in _FUNCS:
            return _FUNCS[node.func.id](*(_eval(a, metrics) for a in node.args))
    raise RuleError(f"expression element not allowed: {ast.dump(node)[:80]}")


def _safe(node: ast.AST, metrics: dict[str, Any]) -> bool:
    try:
        return bool(_eval(node, metrics))
    except MissingMetric:
        return False


def compile_rule(expression: str) -> ast.Expression:
    try:
        tree = ast.parse(expression, mode="eval")
    except SyntaxError as exc:
        raise RuleError(f"invalid rule syntax: {expression!r}") from exc
    return tree


def evaluate_rule(expression: str, metrics: dict[str, Any]) -> bool:
    return _safe(compile_rule(expression), metrics)


def referenced_metrics(expression: str) -> list[str]:
    tree = compile_rule(expression)
    return sorted({n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and n.id not in _FUNCS and n.id != "has"})
