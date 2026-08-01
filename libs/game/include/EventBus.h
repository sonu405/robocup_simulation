#pragma once
#include <type_traits>
#include <variant>

#include "Event.h"

using std::move;

/*
    ------ C++ CONCEPTS USED IN THIS FILE -----
Note that a concept is named boolean condition that is applied on a type.
The type must satisy the condition.
Example:
    template <typename T>
    concept Numeric = std::is_arithmetic_v<T>;

    template <Numeric T>          // constrains T to satisfy the Numeric concept
    T add(T a, T b) { return a + b; }



2. std::disjunction<std::is_same<T, Ts>...>:
   - std::is_same<T, Ts> -- is T the same type as Ts
   - the ... expands our is_same check over every type  in the pack Ts defined
by variadic arguments. So this may expands to std::disjunction<is_same<T,
KeyPressedEvent>, is_same<T, KeyReleasedEvent>> {}
   - std::disjunction<...> is compile time OR -- if any of its argument true --
its True.

3. weak_ptr
   If we store a shared_ptr to a Bus then each object holding the Connection
would have a say on the lifetime of the Bus. A weak_ptr instead says that i want
to check if the bus is still alive when i need it. It has no say in the Bus's
lifetime.
*/

/*
Instead of relying on the subsribter to notify the event system when its
destroybed so that the event system unsubscribes it, we create a RAII based
Connection handle to handle this, because if the listener doesn't unsubscribe as
intended then it can break our system.

The whole job of Connection is automatically unsubscribe when the object goes
out of scope, unless the bus is already gone.

Note that EventBus inherits enable_shared_from_this because it needs to be
managed via std::shared_ptr so it can hand out `weak_ptr` to itself.
*/

class Connection {
 public:
  Connection() = default;

  Connection(std::weak_ptr<void> bus, function<void()> unsubscribeFn)
      : m_Bus(move(bus)), m_Unsubscribe(move(unsubscribeFn)) {}

  ~Connection() { Reset(); }

  // copy constructor is deleted because we don't want two objects to
  // unsubscribe the same event for the same object.
  Connection(const Connection&) = delete;
  Connection& operator=(const Connection&) = delete;

  // Defining move
  Connection(Connection&& other) noexcept { *this = std::move(other); }

  Connection& operator=(Connection&& other) noexcept {
    Reset();
    m_Bus = std::move(other.m_Bus);
    m_Unsubscribe = std::move(other.m_Unsubscribe);
    other.m_Unsubscribe = nullptr;
    return *this;
  }

  void Reset() {
    if (m_Unsubscribe) {
      if (auto locked = m_Bus.lock())  // is bus active?
        m_Unsubscribe();
      m_Unsubscribe = nullptr;
    }
  }

 private:
  std::weak_ptr<void> m_Bus;
  std::function<void()> m_Unsubscribe;
};

/*
    A Type Trait -- struct that computes true/false about types at compile time
*/

template <typename T, typename Variant>
struct is_variant_alternative;  // primary template undefined

// specializing for case when Variant is actually std::variant<Ts...>
// Is T same as any of the types listed in the Variant?
template <typename T, typename... Ts>
struct is_variant_alternative<T, std::variant<Ts...>>
    : std::disjunction<std::is_same<T, Ts>...> {};

template <typename T, typename Variant>
concept VariantAlternative = is_variant_alternative<T, Variant>::value;

/*
T satisfies EventType if and only if T is one of the alternatives
listed inside the "Event" variant.
*/

template <typename T>
concept EventType =
    VariantAlternative<T, Event>;  // Event variant defined in Events.h

/*
If the EventBusImpl class Object is stored by a shared_ptr, then extending
this class with std::enable_shared_from_this allows the EventBusImpl
class to return a pointer to itself from one of its methods.
*/

template <typename... Ts>
class EventBusImpl : public std::enable_shared_from_this<EventBusImpl<Ts...>> {
 private:
  template <typename T>
  struct ListenerEntry {
    uint64_t Id;
    function<void(const T&)> Callback;
  };

  /*
  A tuple where the ith element is vector<ListenerEntry<Ts_i>>
  e.g KeyPressedEvent would have dedicated
  vector<ListenerEntry<KeyPressedEvent>>
  */

  tuple<vector<ListenerEntry<Ts>>...> m_listeners;
  uint64_t m_NextId = 0;

 public:
  template <EventType T>
  // nodiscard means no one can subscribe and descard the Connection return
  // value. If this happens, the destructor is immediately called.
  [[nodiscard]] Connection Subscribe(function<void(const T&)> callback) {
    // std::get gets the vector from the tuple which matches the type T
    auto& vec = std::get<vector<ListenerEntry<T>>>(m_listeners);
    uint64_t id = m_NextId++;
    vec.push_back(ListenerEntry<T>{id, std::move(callback)});

    std::weak_ptr<EventBusImpl> weakSelf = this->weak_from_this();

    return Connection(weakSelf, [weakSelf, id]() {
      if (auto self = weakSelf.lock()) self->template Unsubscribe<T>(id);
    });
  }

  template <EventType T>
  void Unsubscribe(uint64_t id) {
    auto& vec = std::get<vector<ListenerEntry<T>>>(m_listeners);
    std::erase_if(vec, [id](const auto& entry) { return entry.Id == id; });
  }

  void Publish(const Event& e) const {
    std::visit(
        [this](const auto& concreteEvent) {
          using T = std::decay_t<decltype(concreteEvent)>;
          const auto& vec = std::get<vector<ListenerEntry<T>>>(m_listeners);
          for (const auto& entry : vec) {
            entry.Callback(concreteEvent);
          }
        },
        e);
  }
};

// Extract the pack from whatever variant type "Event" happens to be,
// so EventBusImpl's type list can never go out of sync with Events.h

template <typename Variant>
struct EventBusFor;

template <typename... Ts>
struct EventBusFor<std::variant<Ts...>> {
  using type = EventBusImpl<Ts...>;
};

using EventBus = EventBusFor<Event>::type;
