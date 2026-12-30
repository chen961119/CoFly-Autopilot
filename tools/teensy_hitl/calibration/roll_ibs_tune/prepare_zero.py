"""Use the production IBS allocator for both k2 values, in a separate experiment."""
import sys
import prepare
from prepare import BASE, TRIALS, H

WORK=H/'runs/roll_ibs_zero_work'
OUT=H/'runs/roll_ibs_zero'
if __name__=='__main__':
    prepare.W=WORK
    prepare.prepare({'angle6':BASE,'angle24':TRIALS['c24']})
    if len(sys.argv)>1:
        prepare.compile_nodes(sys.argv[1],current_allocator=True)
