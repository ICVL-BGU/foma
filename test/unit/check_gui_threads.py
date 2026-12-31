"""gui_node: no ROS subscriber callback may touch a Qt widget (ROS callbacks
run in their own threads; Qt then crashes at random)."""
import ast, os
SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
tree = ast.parse(open(os.path.join(SRC, 'gui_node.py')).read())
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MainWindow')
methods = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
WIDGET = {'setText', 'text', 'setDisabled', 'setEnabled', 'setStyleSheet', 'setChecked',
          'setValue', 'setFrame', 'show', 'close', 'start', 'singleShot'}


def self_calls(node):
    return {n.func.attr for n in ast.walk(node) if isinstance(n, ast.Call)
            and isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name)
            and n.func.value.id == 'self' and n.func.attr in methods}


bad, seen, todo = [], set(), []
for n in ast.walk(cls):
    if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
            and n.func.attr == 'Subscriber' and len(n.args) >= 3):
        cb = n.args[2]
        todo += [cb.attr] if isinstance(cb, ast.Attribute) else list(self_calls(cb))
assert len(todo) >= 10, todo
while todo:
    name = todo.pop()
    if name in seen:
        continue
    seen.add(name)
    for n in ast.walk(methods[name]):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in WIDGET:
            bad.append(f"{name}:{n.lineno} {n.func.attr}")
    todo += self_calls(methods[name])
assert not bad, "ROS callbacks touch widgets: " + ", ".join(bad)
print(f"{len(seen)} ROS callback methods touch no widget")
