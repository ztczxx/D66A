#include "lua_action.hpp"

int test_lua(lua_State *L){
    const char *message = lua_tostring(L,1);
    printf("Message from lua: %s \n",message);
    return 0;
}