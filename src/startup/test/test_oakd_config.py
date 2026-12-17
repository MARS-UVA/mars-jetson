"""Check the hardware cameras use the expected RGB and depth settings."""

from pathlib import Path

import pytest
import yaml


@pytest.mark.parametrize('side', ['blue', 'orange'])
def test_oakd_streams(side):
    """Keep the stereo inputs at twice the RGB rate with matching dimensions."""
    path = Path(__file__).resolve().parents[1] / 'config' / f'oakd_params_{side}.yaml'
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    for stream in ('rgb', 'left', 'right', 'stereo'):
        settings = params[stream]
        assert settings['i_enable_lazy_publisher'] is False
        assert (settings['i_width'], settings['i_height']) == (512, 320)
        assert settings['i_fps'] == (15.0 if stream == 'rgb' else 30.0)
    assert params['rgb']['i_synced'] and params['stereo']['i_synced']
