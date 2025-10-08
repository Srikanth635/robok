import pytest

import robokudo.cas
import robokudo.types.annotation
import robokudo.types.scene


@pytest.fixture(scope=u'module')
def module_setup(request):
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass


class TestCASObject(object):
    cls = robokudo.cas.CAS

    def test_annotations(self, function_setup):
        cas = self.cls()

        classification = robokudo.types.annotation.Classification()
        classification.source = 'classifier'
        color1 = robokudo.types.annotation.SemanticColor()
        color1.color = 'black';
        color2 = robokudo.types.annotation.SemanticColor()
        color2.color = 'red';

        rs_obj = robokudo.types.scene.ObjectHypothesis()
        rs_obj.annotations.append(classification)
        rs_obj.annotations.append(color1)
        rs_obj.annotations.append(color2)

        classification_list = cas.filter_by_type(robokudo.types.annotation.Classification, rs_obj.annotations)
        color_list = cas.filter_by_type(robokudo.types.annotation.SemanticColor, rs_obj.annotations)

        assert len(classification_list) == 1
        assert len(color_list) == 2
        assert color_list[0] == color1
        assert color_list[1] == color2
