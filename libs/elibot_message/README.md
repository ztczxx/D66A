# elibot_message（机巢侧）

与 `elibot_control/third_party/elibot_message` 同原理：

- 根 `CMakeLists.txt` 在 protobuf 之后 `add_subdirectory(libs/elibot_message)`
- 构建时用本仓 `protoc`（protobuf-32.1）根据 `src/control_messages.proto` 生成  
  `build/libs/elibot_message/generated_proto/control_messages.pb.{cc,h}`
- 产出静态库 `elibot_message::codec`，由 `main_app` 链接

查看生成文件：

```bash
ls build/libs/elibot_message/generated_proto/
```

改 `.proto` 后重新 `cmake --build build -j` 即可重新生成。
