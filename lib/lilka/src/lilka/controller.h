#ifndef LILKA_CONTROLLER_H
#define LILKA_CONTROLLER_H

#include "config.h"

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace lilka {

typedef enum {
    UP = 0,
    DOWN,
    LEFT,
    RIGHT,
    A,
    B,
    C,
    D,
    SELECT,
    START,
    MENU,
    L_TRIGGER,
    R_TRIGGER,
    ANY,
    COUNT,
} Button;

#define LILKA_DEBOUNCE_TIME 10 // 10ms

/// Містить стан кнопки, який був вимінярий в певний момент часу.
typedef struct {
    /// `true`, якщо кнопка була в натиснутому стані в момент виклику `lilka::controller.getState()`.
    bool pressed;
    /// `true`, якщо кнопка була вперше натиснута в момент виклику `lilka::controller.getState()` (до цього була відпущена).
    bool justPressed;
    /// `true`, якщо кнопка була вперше відпущена в момент виклику `lilka::controller.getState()` (до цього була натиснута).
    bool justReleased;
    uint64_t time;
    uint64_t nextRepeatTime;
    uint32_t repeatRate;
    uint32_t repeatDelay;
} ButtonState;

/// Містить стани всіх кнопок, які були виміряні в певний момент часу.
typedef struct {
    ButtonState up;
    ButtonState down;
    ButtonState left;
    ButtonState right;
    ButtonState a;
    ButtonState b;
    ButtonState c;
    ButtonState d;
    ButtonState select;
    ButtonState start;
    ButtonState menu;
    ButtonState l_trigger;
    ButtonState r_trigger;
    /// Спеціальний стан, який містить стани "будь-якої" кнопки.
    ButtonState any;
} State;

// Так, так, тут колись був union... Але doxygen + breathe не люблять union, які містять анонімні структури. :(
typedef ButtonState _StateButtons[Button::COUNT];

/// Клас для роботи з контролером.
///
/// Використовується для вимірювання стану кнопок.
///
/// Приклад використання:
///
/// @code
/// #include <lilka.h>
///
/// void setup() {
///     lilka::begin();
/// }
///
/// void loop() {
///     while (1) {
///         lilka::State state = lilka::controller.getState();
///         if (state.up.justPressed) {
///             Serial.println("Ви щойно натиснули кнопку 'Вгору'");
///         } else if (state.up.justReleased) {
///             Serial.println("Ви щойно відпустили кнопку 'Вгору'");
///         }
///     }
/// }
/// @endcode
class Controller {
public:
    Controller();
    /// Почати вимірювання стану кнопок.
    /// \warning Цей метод викликається автоматично при виклику `lilka::begin()`.
    void begin();
    /// Прочитати стан кнопок та скинути прапорці `justPressed` та `justReleased`.
    State getState();
    /// Прочитати стан кнопок, не скидаючи прапорців `justPressed` та `justReleased`.
    State peekState();
    void resetState();
    /// Встановити глобальний обробник подій, який буде викликатися при натисненні або відпусканні будь-якої кнопки.
    void setGlobalHandler(void (*handler)(Button, bool));
    /// Встановити обробник подій для певної кнопки, який буде викликатися при натисненні або відпусканні цієї кнопки.
    void setHandler(Button button, void (*handler)(bool));
    /// Видалити всі обробники подій.
    void clearHandlers();
    /// Налаштувати автоматичне повторення натискання кнопки.
    ///
    /// Після виклику цього методу кнопка буде автоматично натискатися з певною затримкою та частотою.
    ///
    /// Щоб вимкнути автоматичне повторення натискання кнопки, викличте цей метод з параметрами `delay = 0` та `rate = 0`.
    ///
    /// \param button Кнопка, для якої налаштовується автоматичне повторення натискання.
    /// \param rate Частота автоматичного повторення натискання (кількість натискань на секунду).
    /// \param delay Затримка перед початком автоматичного повторення натискання (в мілісекундах).
    /// \code
    /// // Натискання кнопки "Вгору" буде повторюватись з частотою 5 натискань на секунду після початкової затримки 500 мс:
    /// lilka::controller.setAutoRepeat(lilka::Button::UP, 5, 500);
    /// \endcode
    void setAutoRepeat(Button button, uint32_t rate, uint32_t delay);

private:
    // Input task FreeRTOS semaphore
    SemaphoreHandle_t semaphore;
    void inputTask();
#if LILKA_VERSION == 2 && defined(LILKA_VARIANT) && LILKA_VARIANT == VERTICAL
    void scanMatrix(bool* pressed);
#endif
    State state;
#if LILKA_VERSION == 2 && defined(LILKA_VARIANT) && LILKA_VARIANT == VERTICAL
    int8_t matrixRows[4] = {
        LILKA_MATRIX_ROW1,
        LILKA_MATRIX_ROW2,
        LILKA_MATRIX_ROW3,
        LILKA_MATRIX_ROW4,
    };
    int8_t matrixCols[4] = {
        LILKA_MATRIX_COL1,
        LILKA_MATRIX_COL2,
        LILKA_MATRIX_COL3,
        LILKA_MATRIX_COL4,
    };
    // The third value is the switch polarity: 1 for active-low, 0 for normally closed.
    int8_t matrixMapping[Button::COUNT][3] = {
        {0, 1, 1}, // UP: COL1 ROW3
        {0, 3, 1}, // DOWN: COL2 ROW3
        {0, 2, 1}, // LEFT: COL1 ROW4
        {1, 2, 1}, // RIGHT: COL1 ROW2
        {3, 2, 1}, // A: COL4 ROW3
        {3, 3, 1}, // B: COL4 ROW4
        {3, 1, 1}, // C: X, COL4 ROW2
        {2, 2, 1}, // D: Y, COL3 ROW3
        {1, 3, 1}, // SELECT: COL2 ROW4
        {2, 3, 1}, // START: COL3 ROW4
        {2, 0, 1}, // MENU: COL3 ROW1
        {0, 0, 0}, // L_TRIGGER: COL1 ROW1
        {3, 0, 0}, // R_TRIGGER: COL4 ROW1
        {-1, -1, -1}, // ANY
    };
#else
    int8_t pins[Button::COUNT] = {
        LILKA_GPIO_UP,
        LILKA_GPIO_DOWN,
        LILKA_GPIO_LEFT,
        LILKA_GPIO_RIGHT,
        LILKA_GPIO_A,
        LILKA_GPIO_B,
        LILKA_GPIO_C,
        LILKA_GPIO_D,
        LILKA_GPIO_SELECT,
        LILKA_GPIO_START,
        -1,
        -1,
        -1,
        -1,
    };
#endif
    void (*handlers[Button::COUNT])(bool);
    void (*globalHandler)(Button, bool);
    int8_t _seq[10] = {UP, UP, DOWN, DOWN, LEFT, RIGHT, LEFT, RIGHT, B, A};
    int8_t _seqIndex = 0;
};

/// Екземпляр класу `Controller`, який можна використовувати для вимірювання стану кнопок.
/// Вам не потрібно інстанціювати `Controller` вручну.
extern Controller controller;

} // namespace lilka

#endif // LILKA_CONTROLLER_H
