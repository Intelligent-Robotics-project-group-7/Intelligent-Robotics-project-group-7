"""ZH: 分箱抖动和真实缺口的分析测试，不生成实验数据。
EN: Analytical tests of bin jitter and real gaps; no experimental data are generated.
"""
import pytest
from group7_localisation_eval.temporal_coverage import supported_coverage


def test_regular_sampling_has_full_coverage():
    assert supported_coverage([i*.1 for i in range(101)],0,10,.1)==pytest.approx(1.)


def test_dense_jitter_is_not_a_twenty_five_percent_data_loss():
    stamps=[0]+[i*.1+(.004 if i%2 else -.004) for i in range(1,100)]+[10]
    assert supported_coverage(stamps,0,10,.1)>.95


def test_true_five_second_silence_remains_missing():
    stamps=[i*.1 for i in range(101) if i<=20 or i>=70]
    assert supported_coverage(stamps,0,10,.1)==pytest.approx(.51)


def test_low_frequency_output_cannot_claim_full_coverage():
    assert supported_coverage([i*.2 for i in range(51)],0,10,.1)==pytest.approx(.5)


def test_duplicates_and_outside_window_do_not_inflate_coverage():
    assert supported_coverage([-1,0,0,0,10,10,11],0,10,.1)==pytest.approx(.01)
    assert supported_coverage([],0,10,.1)==0
