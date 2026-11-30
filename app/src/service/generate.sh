#!/bin/bash
/home/xlink/drone_nest/build/libs/thrift-0.22.0/compiler/cpp/bin/thrift -out . --gen cpp ./service.thrift
#  && 
#protoc --cpp_out=.  Report.proto
