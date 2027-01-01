"""pyray structs are constructor functions, so an evaluated `rl.Color | None` stops the whole UI at import."""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DIRS = ("selfdrive/ui", "system/ui")


def evaluated_annotations(tree):
  """Annotations Python evaluates when the module is imported or the function is defined."""
  def walk(node, in_function):
    for child in ast.iter_child_nodes(node):
      function = isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef))
      if function:
        args = child.args
        yield from (a.annotation for a in (*args.posonlyargs, *args.args, *args.kwonlyargs, args.vararg, args.kwarg) if a and a.annotation)
        if child.returns:
          yield child.returns
      elif isinstance(child, ast.AnnAssign) and not in_function:
        yield child.annotation
      yield from walk(child, in_function or function)
  yield from walk(tree, False)


def bad_lines(source):
  tree = ast.parse(source)
  if any(isinstance(n, ast.ImportFrom) and n.module == "__future__" and any(a.name == "annotations" for a in n.names) for n in tree.body):
    return []

  def is_struct(node):
    return isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id in ("rl", "pyray")
  return [n.lineno for annotation in evaluated_annotations(tree) for n in ast.walk(annotation)
          if isinstance(n, ast.BinOp) and isinstance(n.op, ast.BitOr) and (is_struct(n.left) or is_struct(n.right))]


def test_finds_the_mistake():
  assert bad_lines("def f(c: rl.Color | None = None): pass") == [1]
  assert bad_lines("def f() -> rl.Color | None: pass") == [1]
  assert bad_lines("def f(c: 'rl.Color | None' = None): pass") == []
  assert bad_lines("def f() -> tuple[str, rl.Color] | None: pass") == []
  assert bad_lines("def f(self):\n  self.c: rl.Color | None = None") == []


def test_ui_modules_import_with_real_pyray():
  bad = {str(p.relative_to(ROOT)): lines for d in DIRS for p in (ROOT / d).rglob("*.py")
         if (lines := bad_lines(p.read_text(encoding="utf-8")))}
  assert not bad
