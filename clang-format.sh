#!/usr/bin/sh
find src/main/java/first/robot -type f -exec clang-format -i -style=file --assume-filename java {} +