# Copyright 2020 Niryo

int8 NORMAL = 0
int8 HOT = 1  # above the limit

Header header
pkg_a/Motor[] motors
int32 temp  # in Celsius | raw
float64[9] covariance
