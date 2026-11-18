# Personal tests: copy and rename this file, then configure with -DENABLE_MY_TESTING=ON -DMY_TEST_PATH=<your file>.
#
# uvg_add_ci_test(<set> <sequence> <frame count> <uvgvpcc parameters> [THREADS <n>] [LOOPS <n>] [TIMEOUT <s>]) encodes a CI sequence
# (ReadyForWinter, FlowerWave, Gymnast, CasualSquat or BlueBackpack) and compares the bitstream MD5 with tests/ref_md5_<set>.csv.
# Run them with: ctest --test-dir _build/<preset> -R '^my_'

uvg_download_ci_sequences()
uvg_add_ci_test(my FlowerWave 3 "presetName=veryfast,mode=RA,rate=32-42-4")
