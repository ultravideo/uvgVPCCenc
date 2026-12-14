#!/usr/bin/env bash

echo "== Convert ctest log into md5 list =="

if [ $# -ne 1 ]; then
    echo "This script takes as input one file path. Example: 'tests/convertTestLogInListMD5.sh _build/Release/Testing/Temporary/LastTest.log'"
    exit 1
fi

logFile="$1"

if [ ! -f "$logFile" ]; then
    echo "Error: File '$logFile' not found."
    exit 1
fi

mapfile -t lines < "$logFile"

echo
echo "test_name,md5_bitstream,md5_pc;"

declare -A bitstream_md5 decoded_md5

for ((i=0; i<${#lines[@]}; i++)); do
    line="${lines[$i]}"
    if [[ "$line" == *"Test:"*"_md5_bitstream"* ]]; then
        testName=$(echo "$line" | sed -E 's/.*Test: (.*)_md5_bitstream.*/\1/')
        sha_line_index=$((i + 6))
        bitstream_md5[$testName]=$(echo "${lines[$sha_line_index]}" | awk '{print $1}')
    elif [[ "$line" == *"Test:"*"_md5_decoded"* ]]; then
        # Decoded point cloud MD5 (ENABLE_DECODED_MD5_TESTS): the "decoded_md5 <md5> <n> frames" line of the test output
        testName=$(echo "$line" | sed -E 's/.*Test: (.*)_md5_decoded.*/\1/')
        for ((j=i+1; j<${#lines[@]} && j<i+40; j++)); do
            if [[ "${lines[$j]}" == "decoded_md5 "* ]]; then
                decoded_md5[$testName]=$(echo "${lines[$j]}" | awk '{print $2}')
                break
            fi
        done
    fi
done

output_lines=()
for testName in "${!bitstream_md5[@]}"; do
    output_lines+=("${testName},${bitstream_md5[$testName]},${decoded_md5[$testName]};")
done

printf '%s\n' "${output_lines[@]}" | sort

echo
