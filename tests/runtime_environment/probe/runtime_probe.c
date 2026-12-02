#define _GNU_SOURCE
#include <dlfcn.h>
#include <limits.h>
#include <link.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv) {
  if (argc != 3) {
    fprintf(stderr, "Usage: numerical_runtime_probe PINOCCHIO_LIBRARY HPP_FCL_LIBRARY\n");
    return 2;
  }
  void *libraries[2] = {NULL, NULL};
  int result = 0;
  for (int i = 0; i < 2; ++i) {
    const char *filename = strrchr(argv[i + 1], '/');
    libraries[i] = dlopen(filename ? filename + 1 : argv[i + 1], RTLD_NOW | RTLD_LOCAL);
    if (!libraries[i]) {
      fprintf(stderr, "Unable to load numerical library: %s\n", dlerror());
      result = 1;
      break;
    }
    struct link_map *map = NULL;
    char expected[PATH_MAX], actual[PATH_MAX];
    if (dlinfo(libraries[i], RTLD_DI_LINKMAP, &map) != 0 || !map ||
        !realpath(argv[i + 1], expected) || !realpath(map->l_name, actual) ||
        strcmp(expected, actual) != 0) {
      fprintf(stderr, "Loaded numerical library differs from the configured dependency\n");
      result = 1;
      break;
    }
    printf("Loaded %s\n", actual);
  }
  for (int i = 1; i >= 0; --i) {
    if (libraries[i]) dlclose(libraries[i]);
  }
  return result;
}
