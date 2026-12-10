"""Reject unsupported native launch requests before spawning any process."""

import pytest

pytest.importorskip("ament_index_python")
from bitbots_macao_match.local_match import main


@pytest.mark.parametrize(
    "args,reason",
    [
        (["--server-protocol", "model-only", "--vision-mode", "rgbd"], "RGB-D pipeline"),
        (["--server-protocol", "model-only", "--no-render"], "viewer K"),
        (["--startup-timeout", "0"], "must be positive"),
    ],
)
def test_invalid_native_requests_fail_before_resolving_or_starting_server(args, reason, capsys):
    with pytest.raises(SystemExit) as error:
        main(args)
    assert error.value.code == 2
    assert reason in capsys.readouterr().err
