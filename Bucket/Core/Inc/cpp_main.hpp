/**
 * @file cpp_main.hpp
 * @brief Объявляет точку входа C++-логики приложения для вызова из C-кода.
 */
#ifndef CPP_MAIN_HPP_
#define CPP_MAIN_HPP_

#ifdef __cplusplus
extern "C" {
#endif

void cpp_main(void);   // или setup() + loop()

#ifdef __cplusplus
}
#endif

#endif /* CPP_MAIN_HPP_ */
