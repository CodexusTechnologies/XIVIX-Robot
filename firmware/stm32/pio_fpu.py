Import("env")
# the linker has to pick the hard-float libraries too
env.Append(LINKFLAGS=["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "--specs=nano.specs", "--specs=nosys.specs"], LIBS=["m"])
