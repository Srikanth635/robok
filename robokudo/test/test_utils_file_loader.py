import pytest

from robokudo.utils.file_loader import FileLoader


class TestUtilsFileLoader:
    def test_file_loader_find_robokudo(self):
        file_loader = FileLoader()
        assert file_loader.get_ros_pkg_path("robokudo")

    def test_file_loader_non_existing_ros_package(self):
        file_loader = FileLoader()
        assert pytest.raises(OSError, file_loader.get_ros_pkg_path, "skdaopsi2098392183robokud0")

    def test_file_loader_find_file_in_robokudo(self, ):
        file_loader = FileLoader()
        assert file_loader.get_path_to_file_in_ros_package("robokudo", "package.xml")

    def test_file_loader_existing_file_in_non_existing_ros_package(self, ):
        file_loader = FileLoader()
        assert pytest.raises(OSError, file_loader.get_path_to_file_in_ros_package, "skdaopsi2098392183robokud0",
                             "package.xml")

    def test_file_loader_non_existing_file_in_existing_ros_package(self, ):
        file_loader = FileLoader()
        assert pytest.raises(OSError, file_loader.get_path_to_file_in_ros_package, "robokudo",
                             "skdaopsi2098392183robokud0.xml")
