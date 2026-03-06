import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/kaan/TEKNOFEST_TEMA1/install/su_alti_otonom'
