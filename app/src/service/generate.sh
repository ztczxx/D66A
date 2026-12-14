#!/bin/bash
/home/xlink/drone_nest/libs/thrift-0.22.0/build/compiler/cpp/bin/thrift -out . --gen cpp ./service.thrift
#  && 
#protoc --cpp_out=.  Report.proto
