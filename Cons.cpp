#include <iostream>

class A {
 public:
  A() { std::cout << "A created\r\n"; }
  ~A() { std::cout << "A destroyed\r\n"; }
};

class B {
 public:
  B() { std::cout << "B created\r\n"; }
  ~B() { std::cout << "B destroyed\r\n"; }
};

class C {
 public:
  C() { std::cout << "C created\r\n"; }
  ~C() { std::cout << "C destroyed\r\n"; }
};

class Game {
 public:
  C obj4;

  Game() { std::cout << "Game created\r\n"; }

  Game(Game& obj) { this = obj; }

  ~Game() { std::cout << "Game destroyed\r\n"; }

 private:
  C obj1;
  B obj2;
  A obj3;
};

int main() {
  Game g(Game obj);

  return 0;
}