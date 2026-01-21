import logging
import time
from robokudo.utils.decorators import timer_decorator
from unittest.mock import MagicMock

class DummyTimerClass:
    @timer_decorator
    def timer(self):
        time.sleep(0.1)


class TestUtilsDecorators(object):
    def test_timer_decorator_standalone_method(self, capsys):
        @timer_decorator
        def timer():
            time.sleep(0.1)

        timer()
        captured = capsys.readouterr()
        assert "Function 'timer' took" in captured.out


    def test_timer_decorator_class_method_without_logger(self, capsys):
        dummy = DummyTimerClass()

        dummy.timer()
        captured = capsys.readouterr()
        assert "Function 'timer' took" in captured.out

    def test_timer_decorator_class_method_with_logger_self_kwargs(self):
        @timer_decorator
        def timer(self):
            time.sleep(0.1)

        dummy = DummyTimerClass()
        dummy.rk_logger = MagicMock()

        timer(self=dummy)

        dummy.rk_logger.info.assert_called_once()
        assert "Function '<class 'test_utils_decorators.DummyTimerClass'>.timer' took" in dummy.rk_logger.info.call_args[0][0]

    def test_timer_decorator_class_method_with_logger(self):
        dummy = DummyTimerClass()
        dummy.rk_logger = MagicMock()

        dummy.timer()
        dummy.rk_logger.info.assert_called_once()
        assert "Function '<class 'test_utils_decorators.DummyTimerClass'>.timer' took" in dummy.rk_logger.info.call_args[0][0]


