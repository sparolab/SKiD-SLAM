"""When tbai's nodes have their model library (tbai_supervisor.LibraryWatch), on lines of a recorded start."""
import ast
import os

SOURCE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'tbai_supervisor.py')
scope = {}
for part in ast.parse(open(SOURCE).read()).body:   # the class alone: the module needs a ROS environment
    if isinstance(part, ast.ClassDef) and part.name == 'LibraryWatch':
        exec(compile(ast.Module([part], []), SOURCE, 'exec'), scope)
LibraryWatch = scope['LibraryWatch']

START = '[00:04:12.287] [info] [central_controller] Init time: 0 | Fallback controller type: SIT'
CONTROLLER = '[00:05:05.532] [info] [central_controller] Fallback controller: SIT'
MPC = '[2026-12-25 00:05:05.578] [info] [QuadrupedMpcNode.cpp:111] Using SQP MPC'


def test_ready_with_the_second_node():
    w = LibraryWatch()
    assert not w.line('tbai_controller', START)     # printed before the compilation
    assert not w.line('tbai_controller', CONTROLLER)
    assert w.line('tbai_mpc', MPC)


def test_the_other_order_and_only_once():
    w = LibraryWatch()
    assert not w.line('tbai_mpc', MPC)
    assert not w.line('tbai_mpc', MPC)
    assert w.line('tbai_controller', CONTROLLER)
    assert not w.line('tbai_controller', CONTROLLER)   # a later restart


def test_a_line_of_the_other_node_does_not_count():
    w = LibraryWatch()
    assert not w.line('tbai_controller', MPC)
    assert not w.line('tbai_mpc', CONTROLLER)
