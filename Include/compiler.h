#ifndef COMPILER_H
#define COMPILER_H
/* C99 compile-time assertion, supported by GCC, Arm Compiler 5 and armclang. */
#define STATIC_ASSERT(expression, name) typedef char static_assert_##name[(expression) ? 1 : -1]
#endif
