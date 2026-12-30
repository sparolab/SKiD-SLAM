import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src'))
# Commerge's re-implementation of AutoMerge's selection: fetched at its pin by setup_baselines.sh muitare
sys.path.insert(0, os.path.join(HERE, '..', '..', 'thirdparty', 'Commerge', 'python'))
