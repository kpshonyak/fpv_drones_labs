#!/bin/bash
# Запуск усіх модульних тестів із покриттям (без симуляції). Використання: ./scripts/run_tests.sh
cd "$(dirname "$0")/.." || exit 1
python3 -m pytest src/fpv_course/test -v \
    --cov=fpv_course.core --cov-report=term-missing "$@"
